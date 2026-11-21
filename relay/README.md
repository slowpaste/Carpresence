# Teleplisence internet relay

Puts the cockpit on a public hostname (glub.plub.club, via Cloudflare Tunnel) with a login.

    operator browser ──https──▶ Cloudflare ──tunnel──▶ relay (this) ◀──wss /uplink── truck phone app

- **Phone offline:** the same link serves the simulator (the cockpit's `/api/status` has no `ble`).
- **Phone online:** the cockpit switches to live by itself, and drops back to the simulator if the phone goes away.
- **Phone login:** in the app, tap ⚙ → **Internet server** and enter the URL, user and password. The phone stores a one-year device token, not the password, and reconnects on its own.
- **Operators:** log in at the same URL; the browser session lasts 7 days.

## Scan to drive (no user)

The truck's screen shows a QR code with a one-time pairing link (`/pair#k=…`). Scanning it gives a
2-hour guest session with no username or password.
- **Codes:** the phone gets a new one every minute; each works once and expires after 90 s. When one is used, the screen shows a fresh code straight away.
- **Sign out:** ⚙ → **Internet server** → **Sign out all guests** ends every guest session at once. User logins are unaffected.
- **Trade-off:** anyone who can see the screen, in person or on camera, can drive until signed out or for 2 hours.

## Deploy (rack)

    docker compose -f relay/compose.yaml up -d --build
    docker compose -f relay/compose.yaml exec relay python relay.py user add <name>   # prompts for a password

Cloudflare Tunnel: point the public hostname at `http://teleplisence-relay:8080` (cloudflared on the same Docker network) or `http://localhost:8080` (cloudflared on the host). WebSockets need no extra setting.

Users: `relay.py user list | add NAME | remove NAME`. Changing or removing a user signs out all their sessions, including the phone.

## Calls across the internet

By default calls use Cloudflare's public STUN server only. That connects devices on the same network and many home networks, but not phones on 4G (carrier NAT) or strict Wi-Fi: those need a TURN relay. The relay can hand out short-lived **Cloudflare Realtime TURN** credentials (relayed over UDP, TCP or TLS on 443, so it works behind almost any NAT and needs no port forwarding):

1. Cloudflare dashboard → **Realtime** → **TURN Server** → create a key. Note its **Key ID** and **API token**.
2. On the NAS: `sudo docker exec -it teleplisence-relay python /app/relay.py turn set KEY_ID` and paste the API token when asked. It is saved in the data volume (`/data/turn.json`) and tested at once; `turn test` re-checks it, `turn remove` deletes it.

Browsers get credentials that expire in a day, renewed by the relay as needed; the key itself never leaves the NAS. Alternatively, `RELAY_ICE_SERVERS` in the compose file takes a static ICE list (e.g. your own coturn).

## Security notes

- Every page, API and WebSocket needs a login.
- Passwords are stored as PBKDF2-SHA256 hashes, and failed logins are limited to 10 per IP per 10 minutes.
- Cookies are HttpOnly, Secure and SameSite=Lax, and cross-site WebSocket origins are refused.
- Data lives in the `relay-data` volume: `users.json` plus `secret.key`, which signs sessions.
