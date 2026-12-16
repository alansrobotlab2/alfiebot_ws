# SSL Certificates for AlfieVR

This document explains the SSL certificate setup for the AlfieVR web interface. One self-signed certificate serves three ports:

| Port | What | Served by |
|------|------|-----------|
| 8443 | the VR page (HTTPS) | `alfie_teleop_vr` (`config.yaml` `https_port`) |
| 8442 | controller/headset pose WebSocket (WSS) | `alfie_teleop_vr` (`config.yaml` `websocket_port`) |
| 8082 | Foxglove bridge proxy: camera video and robot state for the page (WSS) | nginx (`systemd/foxglove-proxy.conf`, which points at this package's `cert.pem` / `key.pem`) |

## Why SSL Certificates Are Needed

- **WebXR requires HTTPS** (a secure context), and an HTTPS page can only open `wss://` sockets
- **Meta Quest 3 and mobile browsers** are strict about SSL certificate validation
- Self-signed certificates work but must be explicitly trusted on each device

## Current Certificate Details

**Location:** `src/alfie_vr/alfie_vr/cert.pem` and `key.pem`

**Valid For:** 365 days from generation date (the current one: 2026-10-18 to 2027-10-18)

**Subject Alternative Names (SANs):**
- `DNS:localhost`
- `IP:127.0.0.1`
- `IP:192.168.5.1` (AlfieNet router)
- `IP:192.168.50.177` (alternative network)
- `IP:192.168.50.201`

## Symptoms of Expired or Invalid Certificates

### On Desktop (Chrome/Firefox)
- "Your connection is not private" warning
- `NET::ERR_CERT_DATE_INVALID` error
- The video and robot state (Foxglove bridge on 8082) fail to connect

### On Android Phone
- Page refuses to load entirely
- "This site can't provide a secure connection" error
- Blank page with no option to proceed

### On Meta Quest 3
- Page shows SSL error with no "Advanced" option
- WebXR/VR mode button doesn't appear
- Streams show as disconnected even after accepting certificates

### In the Application
- Certificate accept buttons appear but clicking them doesn't help
- Status shows "Error - check certificate" or "Accept the certificate in the new tab, then reload this page"
- Console shows `fetch` or WebSocket errors related to SSL

## How to Check Certificate Expiration

```bash
# View certificate details and expiration date
openssl x509 -in src/alfie_vr/alfie_vr/cert.pem -noout -text | grep -A2 "Validity"

# Quick check of expiration date
openssl x509 -in src/alfie_vr/alfie_vr/cert.pem -noout -enddate
```

## How to Regenerate Certificates

### Step 1: Remove Old Certificates

```bash
cd ~/alfiebot_ws/src/alfie_vr/alfie_vr
rm -f cert.pem key.pem
```

### Step 2: Generate New Certificate with SANs

```bash
openssl req -x509 -newkey rsa:2048 \
  -keyout key.pem \
  -out cert.pem \
  -sha256 -days 365 -nodes \
  -subj "/C=US/ST=Test/L=Test/O=AlfieBot/OU=VR/CN=alfie" \
  -addext "subjectAltName=DNS:localhost,IP:127.0.0.1,IP:192.168.5.1,IP:192.168.50.177,IP:192.168.50.201"
```

**To add additional IP addresses**, append them to the `-addext` line:
```bash
-addext "subjectAltName=DNS:localhost,IP:127.0.0.1,IP:192.168.5.1,IP:192.168.50.177,IP:192.168.50.201,IP:10.0.0.5"
```

### Step 3: Copy to Bringup

`alfie_bringup/certs/` keeps a copy (installed with that package); keep it the same.

```bash
cp cert.pem ~/alfiebot_ws/src/alfie_bringup/certs/
cp key.pem ~/alfiebot_ws/src/alfie_bringup/certs/
```

### Step 4: Verify the New Certificate

```bash
openssl x509 -in cert.pem -noout -text | grep -A2 "Subject Alternative Name"
```

Expected output:
```
X509v3 Subject Alternative Name: 
    DNS:localhost, IP Address:127.0.0.1, IP Address:192.168.5.1, IP Address:192.168.50.177, IP Address:192.168.50.201
```

### Step 5: Restart the VR Server and nginx

The VR node runs in the `groot` bringup group, so `alfie restart groot` (which also restarts the GR00T client and the episode recorder). nginx reads the same files for 8082: `sudo nginx -t && sudo systemctl reload nginx`.

## Accepting Certificates on Devices

After regenerating certificates, each device must accept the new certificate.

### Desktop Browser (Chrome/Firefox)
1. Navigate to `https://192.168.5.1:8443` (or your IP/port)
2. Click "Advanced" → "Proceed to site (unsafe)"
3. Repeat for 8442 and 8082 (`https://192.168.5.1:8082/`; the page's certificate button opens it)

### Android Phone
1. Open Chrome and navigate to `https://192.168.5.1:8443`
2. Tap "Advanced" → "Proceed to site"
3. Repeat for 8442 and 8082
4. **Alternative:** Install certificate in Settings → Security → Install certificates

### Meta Quest 3
1. Open the Quest Browser
2. Navigate to `https://192.168.5.1:8443`
3. Accept the security warning
4. Navigate to `https://192.168.5.1:8442` and `https://192.168.5.1:8082` and accept those certificates too
5. Return to the main VR page and reload

## Troubleshooting

### "Certificate already accepted but still not working"

Each HTTPS port needs its certificate accepted separately:
- Web UI port (8443)
- Controller WebSocket port (8442)
- Foxglove bridge proxy port (8082)

### "Works on PC but not on mobile"

Mobile browsers are stricter. Ensure:
1. The certificate has proper SANs (not just CN=localhost)
2. You're accessing via an IP address listed in the SANs
3. The certificate hasn't expired

### "Quest 3 shows blank page"

1. Clear the Quest browser cache
2. Restart the Quest browser
3. Try accessing each port URL directly first to accept certs

## Certificate Renewal Reminder

**Current certificate expires:** Check with the command above

**Recommended:** Set a calendar reminder to regenerate certificates before expiration (e.g., every 11 months).

## Future Improvements

Consider using:
- **mkcert** - Creates locally-trusted certificates automatically
- **Let's Encrypt** - Free trusted certificates (requires domain name)
- **Tailscale** - Automatic HTTPS for devices on your tailnet
