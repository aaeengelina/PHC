# NAT VPS connectivity diagnosis and changes

Completed: 2026-11-14 (Asia/Shanghai).

## Result

The active Clash Party profile now uses Los Angeles NAT Hysteria2, through
192.129.160.202:27546/UDP -> container port 8388/UDP.
TUN is enabled and the active mode is global. The profile and app settings
were saved. The existing local profile retains its original display name.

Hysteria2 2.13.0 runs as the OpenRC service `hysteria`, enabled in the default
runlevel. Server configuration: /etc/hysteria/config.yaml.
TLS uses a private self-signed certificate with its SHA-256 fingerprint pinned
in the client. Certificate verification is enabled. The certificate expires
on 2027-11-14 at 15:12:51 UTC; replace the certificate and update the client
fingerprint before that date.

The original Shadowsocks server still listens on TCP port 8388 and remains
available as a TCP fallback. Its UDP listener is disabled so Hysteria2 can
use the already-mapped UDP port. SSH remains at public TCP port 10371.

## Measurements

- VPS -> Cloudflare: prior 5 MB short download, about 36 MB/s.
- Windows -> Shadowsocks -> Cloudflare: about 12-32 KB/s, partial timeouts.
- Windows -> native SSH: 708252 application bytes in 81.16 s (8727 B/s).
- Server TCP socket inspection: substantial retransmission and small cwnd.
- Alternate public TCP port and temporary MTU probing did not help.
- Hysteria2 1 MB: HTTP 200, 586677 B/s, complete in 1.704513 s.
- Hysteria2 10 MB, initial 20 Mbps cap: 1935103 B/s, complete in 5.167681 s.
- Hysteria2 10 MB, 50 Mbps cap: 3534155 B/s, complete in 2.829530 s.
- Hysteria2 via TUN, 10 MB: 3941770 B/s (31.53 Mbps), complete in 2.536931 s.
- Google generate_204 via TUN: HTTP 204, 0.660192 s.
- Antigravity public website via TUN: HTTP 200, 1.885771 s.
- Exit check via TUN: 192.129.160.202, country US.

These are short diagnostic measurements, not a guarantee of sustained speed.
The Antigravity website check does not verify login, model access, account
eligibility, or all application API connections.

## Final settings and validation

- Bandwidth settings: client up 20 Mbps / down 50 Mbps;
  server up 50 Mbps / down 20 Mbps.
- Original kernel tcp_mtu_probing=0 restored and verified.
- Hysteria2 and Shadowsocks OpenRC services both report started and enabled.
- Clash configuration validation passed using the installed Mihomo core.
- Hysteria2 TLS fingerprint is pinned; skip-cert-verify is false.
- No root password was saved by the SSH session helper.
- The temporary remote rollback watchdog was disabled after installation.

## Files and backups

Portable client profile: nat-hysteria2.yaml (contains the proxy credential;
keep it private). It is already applied; importing it again is unnecessary.

Local backups: backups/20261114-hysteria2/.
Remote original Shadowsocks config:
/etc/shadowsocks-rust/config.json.before-codex-hysteria

Server service commands if maintenance is ever required:
rc-service hysteria status
rc-service hysteria restart
rc-service shadowsocks status

No server reboot was performed. Automatic startup was checked through OpenRC
configuration and successful service launch.
