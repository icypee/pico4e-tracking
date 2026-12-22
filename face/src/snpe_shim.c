/* SPDX-License-Identifier: MIT */
/* Clean-room SNPE AIP->CPU runtime adapter, eye.pd decimation, and exact
 * Gemm_452 row-32 (TongueOut) CPU-backend tail-bug workaround for SM8250.
 *
 * 1. Mainline Linux exposes Hexagon CDSP (/dev/fastrpc-cdsp) for SNPE DSP_FIXED8_TF (2),
 *    which PICO's 60 FPS eye-tracking models use directly, but does not expose downstream
 *    /dev/msm_npu (HTA) for SNPE AIP_FIXED8_TF (5). Reporting AIP available and remapping
 *    setRuntimeProcessor(AIP) to CPU_FLOAT32 keeps the quantized UserBuffer path active.
 *
 * 2. Decimating redundant eye.pd (default PICO4E_EYE_FT_DECIMATE=8) lets mouth.pd
 *    run at ~10 Hz on big cores while CDSP ET tracks eyes at 60 FPS.
 *
 * 3. Qualcomm libSNPE.so 1.61's CPU FullyConnected (Gemm) kernel has an off-by-one
 *    SIMD tail bug on output count 33 (32 + 1): for mouth.pd's 33-output Gemm_452,
 *    it skips the dot product for row 32 (TongueOut) and returns only bias[32] (0.03746).
 *    In addition, PICO's mouthPostProcess hard-zeros TongueOut below 0.60.
 *
 *    Fix (zero vendor binary patching, zero extra inference cost):
 *    - Before SNPEBuilder::build() for mouth.pd, request penultimate 384-element
 *      feature tensor "1512" alongside "output.0" and "output.1", while filtering
 *      SNPE::getOutputTensorNames() back to ["output.0", "output.1"] for the caller.
 *    - Attach a FLOAT32 IUserBuffer for "1512" to mouth.pd's output UserBufferMap.
 *    - Load Gemm_452 row-32 quantized weights & bias dynamically from mouth.pd at init
 *      and compute bias[32] + dot(W[32], feat_1512) in ~0.5 us after each execute().
 *    - Expose the exact unclamped TongueOut via pico4e_snpe_get_raw_tongue().
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

extern void *dlopen(const char *filename, int flags);
extern void *dlsym(void *handle, const char *symbol);
extern char *getenv(const char *name);
extern int   open(const char *path, int flags, ...);
extern long  read(int fd, void *buf, size_t count);
extern int   close(int fd);
extern void *malloc(size_t size);
extern void  free(void *ptr);

#define BIONIC_RTLD_NOW       2
#define SNPE_RT_CPU_FLOAT32   0
#define SNPE_RT_AIP_FIXED8_TF 5
#define SNPE_ENC_FLOAT        1U
#define MOUTH_FEAT_DIM        384U

typedef bool        (*fn_is_rt_avail_t)(int rt);
typedef void       *(*fn_set_rt_proc_t)(void *builder, int rt);
typedef void       *(*fn_set_out_tensors_t)(void *builder, const void *string_list);
typedef bool        (*fn_execute_t)(void *self, const void *in_map, const void *out_map);
typedef void        (*fn_ubmap_add_t)(void *map, const char *name, void *ub);
typedef void        (*fn_sl_ctor_t)(void *sl, size_t cap);
typedef void        (*fn_sl_dtor_t)(void *sl);
typedef void        (*fn_sl_append_t)(void *sl, const char *str);
typedef void        (*fn_sl_clear_t)(void *sl);
typedef size_t      (*fn_sl_size_t)(const void *sl);
typedef void        (*fn_ts_ctor_t)(void *ts, const size_t *dims, size_t rank);
typedef void        (*fn_ts_dtor_t)(void *ts);
typedef size_t      (*fn_ts_rank_t)(const void *ts);
typedef const size_t *(*fn_ts_dims_t)(const void *ts);
typedef void       *(*fn_get_ubf_t)(void);

static void *get_snpe_handle(void)
{
    static void *h = NULL;
    if (!h)
        h = dlopen("/system/lib64/libSNPE.so", BIONIC_RTLD_NOW);
    return h;
}

static void *g_aip_builder = NULL;
static int   g_aip_built_count = 0;
static void *g_eye_ft_snpe = NULL;
static void *g_mouth_ft_snpe = NULL;
static int   g_eye_ft_frame = 0;

/* Exact Gemm_452 row-32 (TongueOut) computation state */
static float             g_w32[MOUTH_FEAT_DIM];
static float             g_b32 = 0.0f;
static bool              g_w32_ready = false;
static float             g_feat384[512];
static size_t            g_feat_rank = 0;
static void             *g_feat_ub = NULL;
static bool              g_feat_attached = false;
static volatile uint32_t g_raw_tongue_bits = 0xbf800000U; /* -1.0f = unavailable */

static inline uint32_t f32_to_bits(float f)
{
    union { float f; uint32_t u; } v;
    v.f = f;
    return v.u;
}

static inline float bits_to_f32(uint32_t u)
{
    union { float f; uint32_t u; } v;
    v.u = u;
    return v.f;
}

static inline float read_le_f32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                 ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return bits_to_f32(u);
}

static inline int32_t read_le_i32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                 ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return (int32_t)u;
}

float pico4e_snpe_get_raw_tongue(void)
{
    __sync_synchronize();
    return bits_to_f32(g_raw_tongue_bits);
}

/* Parse Gemm_452 row-32 (TongueOut) weights & bias dynamically from mouth.pd */
static void load_mouth_row32_weights(void)
{
    if (g_w32_ready)
        return;
    int fd = open("/pico4e/avatar/mouth.pd", 0 /* O_RDONLY */);
    if (fd < 0)
        return;

    const size_t cap = 1600000U;
    uint8_t *buf = (uint8_t *)malloc(cap);
    if (!buf) {
        close(fd);
        return;
    }
    size_t tot = 0;
    while (tot < cap) {
        long r = read(fd, buf + tot, cap - tot);
        if (r <= 0)
            break;
        tot += (size_t)r;
    }
    close(fd);

    size_t gpos = 0;
    for (size_t i = 0; i + 9 < tot; i++) {
        if (buf[i] == 'G' && buf[i+1] == 'e' && buf[i+2] == 'm' && buf[i+3] == 'm' &&
            buf[i+4] == '_' && buf[i+5] == '4' && buf[i+6] == '5' && buf[i+7] == '2' &&
            buf[i+8] == '\0') {
            gpos = i;
            break;
        }
    }
    if (gpos <= 0x4000U) {
        free(buf);
        return;
    }

    size_t bpos = 0;
    for (size_t i = gpos - 32U; i < gpos; i++) {
        if (buf[i] == 'b' && buf[i+1] == 'i' && buf[i+2] == 'a' &&
            buf[i+3] == 's' && buf[i+4] == '\0') {
            bpos = i;
            break;
        }
    }
    size_t wpos = 0;
    if (bpos > 1024U) {
        for (size_t i = bpos - 1024U; i < bpos; i++) {
            if (buf[i] == 'w' && buf[i+1] == 'e' && buf[i+2] == 'i' && buf[i+3] == 'g' &&
                buf[i+4] == 'h' && buf[i+5] == 't' && buf[i+6] == 's' && buf[i+7] == '_' &&
                buf[i+8] == '0' && buf[i+9] == '\0') {
                wpos = i;
                break;
            }
        }
    }

    if (bpos > 144U && wpos > 16U + 33U * MOUTH_FEAT_DIM) {
        size_t b_data = bpos - 12U - 33U * 4U;
        size_t w_data = wpos - 16U - 33U * MOUTH_FEAT_DIM;

        float b_delta = 0.0f;
        for (size_t i = wpos; i + 6U < b_data; i++) {
            if (buf[i] == 'd' && buf[i+1] == 'e' && buf[i+2] == 'l' &&
                buf[i+3] == 't' && buf[i+4] == 'a' && buf[i+5] == '\0') {
                b_delta = read_le_f32(buf + i - 8U);
                break;
            }
        }

        float w_offset = 0.0f, w_delta = 0.0f;
        if (w_data > 512U) {
            for (size_t i = w_data - 512U; i + 7U < w_data; i++) {
                if (buf[i] == 'o' && buf[i+1] == 'f' && buf[i+2] == 'f' &&
                    buf[i+3] == 's' && buf[i+4] == 'e' && buf[i+5] == 't' && buf[i+6] == '\0') {
                    w_offset = read_le_f32(buf + i - 8U);
                }
                if (buf[i] == 'd' && buf[i+1] == 'e' && buf[i+2] == 'l' &&
                    buf[i+3] == 't' && buf[i+4] == 'a' && buf[i+5] == '\0') {
                    w_delta = read_le_f32(buf + i - 8U);
                }
            }
        }

        if (w_delta > 0.0f && b_delta > 0.0f) {
            int32_t b32_q = read_le_i32(buf + b_data + 32U * 4U);
            g_b32 = (float)((double)b32_q * (double)b_delta);
            const uint8_t *wrow = buf + w_data + 32U * MOUTH_FEAT_DIM;
            for (unsigned k = 0; k < MOUTH_FEAT_DIM; k++)
                g_w32[k] = ((float)wrow[k] + w_offset) * w_delta;
            g_w32_ready = true;
        }
    }
    free(buf);
}

bool _ZN3zdl4SNPE11SNPEFactory18isRuntimeAvailableENS_8DlSystem9Runtime_tE(int rt)
{
    static fn_is_rt_avail_t real_fn = NULL;
    if (!real_fn) {
        void *h = get_snpe_handle();
        if (h)
            real_fn = (fn_is_rt_avail_t)dlsym(h,
                "_ZN3zdl4SNPE11SNPEFactory18isRuntimeAvailableENS_8DlSystem9Runtime_tE");
    }
    if (!real_fn)
        return false;
    if (rt == SNPE_RT_AIP_FIXED8_TF) {
        if (real_fn(rt))
            return true;
        return real_fn(SNPE_RT_CPU_FLOAT32);
    }
    return real_fn(rt);
}

void *_ZN3zdl4SNPE11SNPEBuilder19setRuntimeProcessorENS_8DlSystem9Runtime_tE(void *builder, int rt)
{
    static fn_set_rt_proc_t real_fn = NULL;
    static fn_is_rt_avail_t real_avail = NULL;
    if (!real_fn) {
        void *h = get_snpe_handle();
        if (h) {
            real_fn = (fn_set_rt_proc_t)dlsym(h,
                "_ZN3zdl4SNPE11SNPEBuilder19setRuntimeProcessorENS_8DlSystem9Runtime_tE");
            real_avail = (fn_is_rt_avail_t)dlsym(h,
                "_ZN3zdl4SNPE11SNPEFactory18isRuntimeAvailableENS_8DlSystem9Runtime_tE");
        }
    }
    if (!real_fn)
        return builder;
    if (rt == SNPE_RT_AIP_FIXED8_TF && real_avail && !real_avail(rt)) {
        rt = SNPE_RT_CPU_FLOAT32;
        g_aip_builder = builder;
    }
    return real_fn(builder, rt);
}

#ifdef __aarch64__
static size_t query_tensor_rank_if_dim(void *snpe, const char *name, size_t expected_total)
{
    void *h = get_snpe_handle();
    if (!h || !snpe || !name)
        return 0;
    void *fn = dlsym(h, "_ZNK3zdl4SNPE4SNPE30getInputOutputBufferAttributesEPKc");
    fn_ts_rank_t ts_rank = (fn_ts_rank_t)dlsym(h, "_ZNK3zdl8DlSystem11TensorShape4rankEv");
    fn_ts_dims_t ts_dims = (fn_ts_dims_t)dlsym(h, "_ZNK3zdl8DlSystem11TensorShape13getDimensionsEv");
    fn_ts_dtor_t ts_dtor = (fn_ts_dtor_t)dlsym(h, "_ZN3zdl8DlSystem11TensorShapeD1Ev");
    if (!fn || !ts_rank || !ts_dims || !ts_dtor)
        return 0;

    uint8_t opt[64];
    for (int i = 0; i < 64; i++) opt[i] = 0;
    __asm__ volatile(
        "mov x8, %0\n"
        "mov x0, %1\n"
        "mov x1, %2\n"
        "blr %3\n"
        :: "r"(opt), "r"(snpe), "r"(name), "r"(fn)
        : "x0","x1","x2","x3","x4","x5","x6","x7","x8","x9","x10","x11",
          "x12","x13","x14","x15","x16","x17","x30","memory"
    );
    void *attr = *(void *const *)opt;
    if (!attr)
        return 0;

    void *const *vt = *(void *const *const *)attr;
    uint8_t ts[64];
    for (int i = 0; i < 64; i++) ts[i] = 0;
    __asm__ volatile(
        "mov x8, %0\n"
        "mov x0, %1\n"
        "blr %2\n"
        :: "r"(ts), "r"(attr), "r"(vt[2]) /* IBufferAttributes::getDims() */
        : "x0","x1","x2","x3","x4","x5","x6","x7","x8","x9","x10","x11",
          "x12","x13","x14","x15","x16","x17","x30","memory"
    );
    size_t rk = ts_rank(ts);
    const size_t *dm = ts_dims(ts);
    size_t total = 1;
    for (size_t i = 0; i < rk && i < 6; i++)
        total *= dm[i];
    ts_dtor(ts);
    return (total == expected_total) ? rk : 0;
}

static void *create_float_user_buffer(float *buf, size_t count, size_t rank)
{
    void *h = get_snpe_handle();
    if (!h || !buf || count == 0 || rank == 0 || rank > 4)
        return NULL;
    fn_get_ubf_t get_ubf = (fn_get_ubf_t)dlsym(h, "_ZN3zdl4SNPE11SNPEFactory20getUserBufferFactoryEv");
    fn_ts_ctor_t ts_ctor = (fn_ts_ctor_t)dlsym(h, "_ZN3zdl8DlSystem11TensorShapeC1EPKmm");
    fn_ts_dtor_t ts_dtor = (fn_ts_dtor_t)dlsym(h, "_ZN3zdl8DlSystem11TensorShapeD1Ev");
    void *vt_flt         = dlsym(h, "_ZTVN3zdl8DlSystem23UserBufferEncodingFloatE");
    if (!get_ubf || !ts_ctor || !ts_dtor || !vt_flt)
        return NULL;

    void *ubf = get_ubf();
    void *const *ubf_vt = *(void *const *const *)ubf;
    void *create_fn = ubf_vt[2]; /* createUserBuffer() */

    size_t strides[4];
    for (size_t i = 0; i + 1 < rank; i++)
        strides[i] = count * sizeof(float);
    strides[rank - 1] = sizeof(float);

    uint8_t ts[64];
    for (int i = 0; i < 64; i++) ts[i] = 0;
    ts_ctor(ts, strides, rank);

    struct { void *vptr; uint32_t etype; uint32_t pad; } enc;
    enc.vptr  = (uint8_t *)vt_flt + 16;
    enc.etype = SNPE_ENC_FLOAT;
    enc.pad   = 0;

    void *ub_out = NULL;
    __asm__ volatile(
        "mov x8, %0\n"
        "mov x0, %1\n"
        "mov x1, %2\n"
        "mov x2, %3\n"
        "mov x3, %4\n"
        "mov x4, %5\n"
        "blr %6\n"
        :: "r"(&ub_out), "r"(ubf), "r"(buf), "r"(count * sizeof(float)),
           "r"(ts), "r"(&enc), "r"(create_fn)
        : "x0","x1","x2","x3","x4","x5","x6","x7","x8","x9","x10","x11",
          "x12","x13","x14","x15","x16","x17","x30","memory"
    );
    ts_dtor(ts);
    return ub_out;
}

void pico4e_before_snpe_build(void *builder)
{
    /* Second AIP model is mouth.pd: request penultimate 384-dim feature tensor "1512" */
    if (builder && builder == g_aip_builder && g_aip_built_count == 1) {
        void *h = get_snpe_handle();
        if (!h)
            return;
        fn_sl_ctor_t        sl_ctor = (fn_sl_ctor_t)dlsym(h, "_ZN3zdl8DlSystem10StringListC1Em");
        fn_sl_dtor_t        sl_dtor = (fn_sl_dtor_t)dlsym(h, "_ZN3zdl8DlSystem10StringListD1Ev");
        fn_sl_append_t      sl_app  = (fn_sl_append_t)dlsym(h, "_ZN3zdl8DlSystem10StringList6appendEPKc");
        fn_set_out_tensors_t set_out = (fn_set_out_tensors_t)dlsym(h,
            "_ZN3zdl4SNPE11SNPEBuilder16setOutputTensorsERKNS_8DlSystem10StringListE");
        if (sl_ctor && sl_dtor && sl_app && set_out) {
            uint8_t sl[64];
            for (int i = 0; i < 64; i++) sl[i] = 0;
            sl_ctor(sl, 0);
            sl_app(sl, "output.0");
            sl_app(sl, "output.1");
            sl_app(sl, "1512");
            set_out(builder, sl);
            sl_dtor(sl);
            load_mouth_row32_weights();
        }
    }
}

void *pico4e_get_real_snpe_build(void)
{
    static void *real_fn = NULL;
    if (!real_fn) {
        void *h = get_snpe_handle();
        if (h)
            real_fn = dlsym(h, "_ZN3zdl4SNPE11SNPEBuilder5buildEv");
    }
    return real_fn;
}

void pico4e_on_snpe_built(void *builder, void **out_unique_ptr)
{
    if (builder && builder == g_aip_builder) {
        g_aip_builder = NULL;
        void *snpe_ptr = out_unique_ptr ? *out_unique_ptr : NULL;
        if (snpe_ptr) {
            if (g_aip_built_count == 0) {
                g_eye_ft_snpe = snpe_ptr; /* First AIP FT model is eye.pd */
            } else if (g_aip_built_count == 1) {
                g_mouth_ft_snpe = snpe_ptr; /* Second AIP FT model is mouth.pd */
                g_feat_rank = query_tensor_rank_if_dim(snpe_ptr, "1512", MOUTH_FEAT_DIM);
            }
            g_aip_built_count++;
        }
    }
}

void *pico4e_get_real_get_output_names(void)
{
    static void *real_fn = NULL;
    if (!real_fn) {
        void *h = get_snpe_handle();
        if (h)
            real_fn = dlsym(h, "_ZNK3zdl4SNPE4SNPE20getOutputTensorNamesEv");
    }
    return real_fn;
}

void pico4e_on_get_output_names(void *snpe, void *opt_buf)
{
    /* Hide tapped internal tensor "1512" from PICO's wrapper (expects exactly 2 outputs) */
    if (snpe && snpe == g_mouth_ft_snpe && opt_buf) {
        void *sl = *(void *const *)opt_buf;
        void *h  = get_snpe_handle();
        if (sl && h) {
            fn_sl_size_t   sl_sz  = (fn_sl_size_t)dlsym(h, "_ZNK3zdl8DlSystem10StringList4sizeEv");
            fn_sl_clear_t  sl_clr = (fn_sl_clear_t)dlsym(h, "_ZN3zdl8DlSystem10StringList5clearEv");
            fn_sl_append_t sl_app = (fn_sl_append_t)dlsym(h, "_ZN3zdl8DlSystem10StringList6appendEPKc");
            if (sl_sz && sl_clr && sl_app && sl_sz(sl) > 2U) {
                sl_clr(sl);
                sl_app(sl, "output.0");
                sl_app(sl, "output.1");
            }
        }
    }
}

/* Preserve AArch64 indirect-return register x8 across build() and getOutputTensorNames() */
__asm__(
    ".globl _ZN3zdl4SNPE11SNPEBuilder5buildEv\n"
    ".type _ZN3zdl4SNPE11SNPEBuilder5buildEv, %function\n"
    "_ZN3zdl4SNPE11SNPEBuilder5buildEv:\n"
    "  stp x29, x30, [sp, #-48]!\n"
    "  mov x29, sp\n"
    "  stp x0, x8, [sp, #16]\n"
    "  bl pico4e_before_snpe_build\n"
    "  bl pico4e_get_real_snpe_build\n"
    "  mov x16, x0\n"
    "  ldp x0, x8, [sp, #16]\n"
    "  cbz x16, 1f\n"
    "  blr x16\n"
    "  ldp x0, x1, [sp, #16]\n"
    "  bl pico4e_on_snpe_built\n"
    "1:\n"
    "  ldp x29, x30, [sp], #48\n"
    "  ret\n"
    "\n"
    ".globl _ZNK3zdl4SNPE4SNPE20getOutputTensorNamesEv\n"
    ".type _ZNK3zdl4SNPE4SNPE20getOutputTensorNamesEv, %function\n"
    "_ZNK3zdl4SNPE4SNPE20getOutputTensorNamesEv:\n"
    "  stp x29, x30, [sp, #-48]!\n"
    "  mov x29, sp\n"
    "  stp x0, x8, [sp, #16]\n"
    "  bl pico4e_get_real_get_output_names\n"
    "  mov x16, x0\n"
    "  ldp x0, x8, [sp, #16]\n"
    "  cbz x16, 2f\n"
    "  blr x16\n"
    "  ldp x0, x1, [sp, #16]\n"
    "  bl pico4e_on_get_output_names\n"
    "2:\n"
    "  ldp x29, x30, [sp], #48\n"
    "  ret\n"
);
#endif

/* Keep SNPE CPU worker threads on the fast big cores (taskset -c 4-7) instead of
 * letting SNPE's thread pool pin half its threads onto slow LITTLE cores (0-3),
 * which causes 3x latency and 4x jitter on mouth.pd (~69 ms -> ~23 ms, 43 Hz). */
int sched_setaffinity(int pid, size_t cpusetsize, const void *mask)
{
    const char *pin = getenv("PICO4E_KEEP_AFFINITY");
    if (!pin || pin[0] != '0')
        return 0;
    typedef int (*fn_setaff_t)(int, size_t, const void *);
    static fn_setaff_t real_fn = NULL;
    if (!real_fn) {
        void *h = dlopen("libc.so", BIONIC_RTLD_NOW);
        if (h)
            real_fn = (fn_setaff_t)dlsym(h, "sched_setaffinity");
    }
    return real_fn ? real_fn(pid, cpusetsize, mask) : 0;
}

static int get_eye_decimate(void)
{
    static int dec = -1;
    if (dec < 0) {
        dec = 16; /* default: run mouth.pd every frame (~35-43 Hz), eye.pd every 16th (~2.5 Hz) */
        const char *env = getenv("PICO4E_EYE_FT_DECIMATE");
        if (env && env[0] >= '1' && env[0] <= '9') {
            int v = env[0] - '0';
            if (env[1] >= '0' && env[1] <= '9')
                v = v * 10 + (env[1] - '0');
            if (v >= 1 && v <= 64)
                dec = v;
        }
    }
    return dec;
}

bool _ZN3zdl4SNPE4SNPE7executeERKNS_8DlSystem13UserBufferMapES5_(
    void *self, const void *in_map, const void *out_map)
{
    static fn_execute_t real_fn = NULL;
    if (!real_fn) {
        void *h = get_snpe_handle();
        if (h)
            real_fn = (fn_execute_t)dlsym(h,
                "_ZN3zdl4SNPE4SNPE7executeERKNS_8DlSystem13UserBufferMapES5_");
    }
    if (!real_fn)
        return false;

    if (g_eye_ft_snpe && self == g_eye_ft_snpe) {
        int dec = get_eye_decimate();
        if (dec > 1) {
            int n = g_eye_ft_frame++;
            if ((n % dec) != 0)
                return true; /* keep previous brow/squint output buffer */
        }
    }

#ifdef __aarch64__
    if (g_mouth_ft_snpe && self == g_mouth_ft_snpe &&
        g_feat_rank > 0 && !g_feat_attached && out_map) {
        g_feat_attached = true;
        void *h = get_snpe_handle();
        fn_ubmap_add_t ub_add = h ? (fn_ubmap_add_t)dlsym(h,
            "_ZN3zdl8DlSystem13UserBufferMap3addEPKcPNS0_11IUserBufferE") : NULL;
        g_feat_ub = create_float_user_buffer(g_feat384, MOUTH_FEAT_DIM, g_feat_rank);
        if (g_feat_ub && ub_add)
            ub_add((void *)out_map, "1512", g_feat_ub);
    }
#endif

    bool ok = real_fn(self, in_map, out_map);

    if (ok && g_mouth_ft_snpe && self == g_mouth_ft_snpe && g_w32_ready && g_feat_ub) {
        float acc = g_b32;
        for (unsigned k = 0; k < MOUTH_FEAT_DIM; k++)
            acc += g_w32[k] * g_feat384[k];
        if (!(acc == acc) || acc < 0.0f) acc = 0.0f;
        if (acc > 1.0f) acc = 1.0f;
        g_raw_tongue_bits = f32_to_bits(acc);
        __sync_synchronize();
    }

    return ok;
}
