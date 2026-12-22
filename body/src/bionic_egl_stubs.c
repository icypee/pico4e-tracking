/*
 * Minimal Bionic AArch64 stub for libEGL.so and libGLESv2.so.
 *
 * libAlgSwiftBodyPose.so and libbytenn.so link DT_NEEDED libEGL.so / libGLESv2.so
 * for optional OpenGL ES inference, whereas Swift 2.0 runs on the CPU ByteNN
 * backend (s2/cpu/...). These stubs satisfy Bionic dynamic linking cleanly with
 * zero runtime dependencies (-nostdlib).
 */
#include <stdint.h>

#define EXPORT __attribute__((visibility("default")))

#ifdef BUILD_STUB_EGL
EXPORT void *eglGetDisplay(void *d) { (void)d; return (void *)0; }
EXPORT int   eglInitialize(void *d, int *maj, int *min) { (void)d; (void)maj; (void)min; return 0; }
EXPORT int   eglTerminate(void *d) { (void)d; return 1; }
EXPORT int   eglBindAPI(unsigned int api) { (void)api; return 0; }
EXPORT int   eglChooseConfig(void *d, const int *a, void **c, int s, int *n) {
    (void)d; (void)a; (void)c; (void)s; if (n) *n = 0; return 0;
}
EXPORT void *eglCreateContext(void *d, void *c, void *sh, const int *a) {
    (void)d; (void)c; (void)sh; (void)a; return (void *)0;
}
EXPORT void *eglCreatePbufferSurface(void *d, void *c, const int *a) {
    (void)d; (void)c; (void)a; return (void *)0;
}
EXPORT void *eglCreateImageKHR(void *d, void *ctx, unsigned int t, void *b, const int *a) {
    (void)d; (void)ctx; (void)t; (void)b; (void)a; return (void *)0;
}
EXPORT int   eglDestroyImageKHR(void *d, void *img) { (void)d; (void)img; return 0; }
EXPORT void *eglGetCurrentContext(void) { return (void *)0; }
EXPORT void *eglGetCurrentDisplay(void) { return (void *)0; }
EXPORT int   eglMakeCurrent(void *d, void *dr, void *rd, void *ctx) {
    (void)d; (void)dr; (void)rd; (void)ctx; return 0;
}
#endif

#ifdef BUILD_STUB_GLESV2
EXPORT void glBindFramebuffer(unsigned int t, unsigned int fb) { (void)t; (void)fb; }
EXPORT void glBindTexture(unsigned int t, unsigned int tex) { (void)t; (void)tex; }
EXPORT unsigned int glCheckFramebufferStatus(unsigned int t) { (void)t; return 0; }
EXPORT void glCopyTexSubImage2D(unsigned int t, int l, int xo, int yo, int x, int y, int w, int h) {
    (void)t; (void)l; (void)xo; (void)yo; (void)x; (void)y; (void)w; (void)h;
}
EXPORT void glDeleteFramebuffers(int n, const unsigned int *fb) { (void)n; (void)fb; }
EXPORT void glDeleteTextures(int n, const unsigned int *tx) { (void)n; (void)tx; }
EXPORT void glEGLImageTargetTexture2DOES(unsigned int t, void *img) { (void)t; (void)img; }
EXPORT void glFinish(void) {}
EXPORT void glFramebufferTexture2D(unsigned int t, unsigned int a, unsigned int tt, unsigned int tx, int l) {
    (void)t; (void)a; (void)tt; (void)tx; (void)l;
}
EXPORT void glGenFramebuffers(int n, unsigned int *fb) {
    if (fb) for (int i = 0; i < n; i++) fb[i] = 0;
}
EXPORT void glGenTextures(int n, unsigned int *tx) {
    if (tx) for (int i = 0; i < n; i++) tx[i] = 0;
}
EXPORT unsigned int glGetError(void) { return 0; }
EXPORT void glGetFloatv(unsigned int p, float *d) { (void)p; if (d) *d = 0.0f; }
EXPORT void glGetIntegerv(unsigned int p, int *d) { (void)p; if (d) *d = 0; }
EXPORT void glTexImage2D(unsigned int t, int l, int inf, int w, int h, int b, unsigned int f, unsigned int ty, const void *px) {
    (void)t; (void)l; (void)inf; (void)w; (void)h; (void)b; (void)f; (void)ty; (void)px;
}
EXPORT void glTexParameterf(unsigned int t, unsigned int p, float v) { (void)t; (void)p; (void)v; }
EXPORT void glViewport(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
#endif
