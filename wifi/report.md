# Wi-Fi freezes Steam Link every five minutes

**Where:** the headset's system (Wi-Fi)

**What happened, and what did you expect?**

`docs/internals/network.md` says NetworkManager uses the Frame's iwd backend. On my headset it runs `wpa_supplicant`, and iwd
never starts. The package `steamos-customizations-deckard` 20260823.1-2 has the setting commented out in
`/usr/lib/NetworkManager/conf.d/10-steamos-defaults.conf`:

```
# deckard: not turning this on until we switch to iwd
#[device]
#wifi.backend=iwd
```

So pico4-base's `/etc/iwd/main.conf` and `wifi.iwd.autoconnect=false` have no effect.

It matters for Steam Link: on my home network NetworkManager gives wpa_supplicant a background scan,
`bgscan simple:30:-65:300`, which leaves the stream's channel every 300 s. Streams froze for about 5 s every 305 s.

**Steps to reproduce**

1. `pgrep -a 'iwd|wpa_supplicant'` shows only `wpa_supplicant`.
2. `journalctl -u NetworkManager | grep bgscan` shows `simple:30:-65:300`. I believe this needs a WPA2 or WPA3 personal
   network with fast roaming (802.11r); one network here got `simple:30:-70:86400`, once a day.
3. Stream with Steam Link for more than 10 minutes and watch for a freeze every five minutes.

**Workaround:** name the access point in the connection (`nmcli connection modify NAME 802-11-wireless.bssid AP`) and
reconnect; NetworkManager then leaves `bgscan` out. In about two hours of streaming logs since, the five-minute pattern is
gone. The drawback: the headset no longer roams between access points.

**What I have not checked:** iwd as the backend on this image, and other headsets. The PC log with the freezes has been
overwritten; the 305 s come from my notes of that night.

**Question:** should pico4-base set `wifi.backend=iwd`, or should wpa_supplicant stay, with the scan off while streaming and
the documents corrected? I can try either on my headset.

**Version:** built from phoenix 1694503 with local changes for the PICO 4 Enterprise; packages 2026.12.6; NetworkManager 1.52.1-1.1.

**About me:** I'm not a programmer. I had a lot of AI usage to spare and wanted to put it to good use, so AI assistants
(mainly Claude) found and wrote this. I can't help much with questions about the code or with changes to it, but I can try things on my
headset. If that makes it too much work for you, feel free to close this, or to take over whatever is useful.
