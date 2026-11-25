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

## AI agents (MCP)

An AI can drive the truck through `https://<host>/mcp`, an [MCP](https://modelcontextprotocol.io) endpoint (streamable HTTP, JSON replies). It gives goals and the phone's brain does the driving, the same way click-to-navigate works in the cockpit.

**AI mode.** Agents only act while AI mode is on. It starts off; a person logged in with a user (not a scan-to-drive guest) switches it in the cockpit: **Driving** menu → **AI mode**. There you also see which agents have tokens and which are connected, make a new token (shown once, with a ready `claude mcp add` command) and remove one. With AI mode off, agents can connect and list tools but every action is refused; switching it off cancels a running agent's goal and disconnects it. The state is kept in `/data/agents.json`.

**Give an agent a token** in the cockpit (above), or on the NAS (the token is shown once):

    sudo docker exec -it teleplisence-relay python /app/relay.py agent add <name>    # --days N, default 90

- `agent list` shows agents. `agent remove NAME` revokes the token at once, and `agent add` again replaces it.
- An agent token only opens `/mcp`. It can't open the cockpit, the operator socket, the phone uplink or `/api/*`, and no password logs in as an agent.

**Connect.** In Claude Code:

    claude mcp add --transport http truck https://<host>/mcp --header "Authorization: Bearer <token>"

Any MCP client works the same way, or plain JSON-RPC: `POST /mcp` with `Authorization: Bearer <token>` and a body like `{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"get_status","arguments":{}}}`.

**Tools.** Positions are metres in the truck's map frame; headings are degrees counter-clockwise from +x.

| Tool | What it does |
| --- | --- |
| `get_status` | Pose, what autonomy is doing (goal, result, manoeuvre), map lost, tilt, truck link, whether a person is connected, driving or holding E-STOP, the people the leg tracker sees (distance, bearing, side), following state, what the face's dot felt recently (toppled, righted, bump, hit a wall, spun), recent brain events |
| `get_camera_frame` | The newest forward camera JPEG |
| `get_map` | `format: "image"`: a PNG (black obstacles, white free, grey unknown, a line every metre, red truck with heading, green goal, orange people) plus its scale and origin. `format: "json"`: rows of `#` / `.` / space at `cell_m` (5–50 cm, default 10 cm; a coarse cell is an obstacle if any part is), the world position of the bottom-left cell, the pose, goal and people |
| `go_to` | Drive to `x, y` (within 50 m) |
| `go_relative` | Drive to `forward_m` ahead and `left_m` to the left (within 5 m) |
| `follow_person` | `on`: follow the nearest person walking ahead (the brain's leg follower); `on: false` stops |
| `stop` | Cancel the goal or following |
| `wait_for_arrival` | Wait up to `timeout_s` (≤ 60 s) for the goal to end: arrived, blocked, stopped… |
| `honk` | The horn |
| `say` | Speaks up to 200 characters aloud (Android text-to-speech on the phone) in a speech bubble; optional `mood`; waits until said unless `wait: false` |
| `think` | A silent thought bubble (up to 200 characters); optional `mood` |
| `set_mood` | The face's expression: neutral, happy, excited, curious, thinking, surprised, sad, confused, sleepy |
| `listen` | A red recording dot and a chime, then speech-to-text on the phone until people pause or `timeout_s` (≤ 15 s), and a closing chime. Returns the words; no audio is kept or sent |

**The AI on the truck screen.** While an agent is connected, the screen shows it as an expressive dot instead of the QR code; tap it to bring the code back for 20 s. The dot morphs into the speech or thought bubble, shrinking to a small dot at the tail, and back. Spoken words darken in the bubble as they are said. During a call the dot sits small in a corner over the video, and the screen sways as usual.

Outside a call the screen holds still and the dot itself feels the truck (`public/js/agent-body.js`, from the phone's accelerometer and gyro): it leans down slopes, is thrown forward when braking and outward in turns, and squashes against the screen's edges (squeezed `> <` eyes after a hard hit). Tipped over, it tumbles against the low side with dizzy spiral eyes, then shakes itself off once the truck is upright; spinning on the spot makes it dizzy; a sharp bump makes it hop; a long still, quiet spell makes it drowsy. Its eyes look where it is driving (into turns, backwards when reversing), glance now and then at the next point of its planned path, and when stopped look at the person it follows or the nearest person within 3 m. Bubbles only jiggle a little, so they stay readable. The ⚙ **Picture sway** setting scales all of this (off = a calm dot). These moments are reported to the agent in `get_status` (`feltRecently`). On the phone, ⚙ → **AI voice** and **AI listening** switch speaking and listening off (bubbles still show). Listening uses on-device recognition when the phone has it, and is refused during a call.

**Safety:**
- **People first.** `go_to` and `go_relative` are refused while a person moves the sticks or holds E-STOP (and for 5 s after), and while a person's own goal is running. A person's stick input or goal cancels the agent's goal; that is the brain's normal behaviour.
- **Dead-man rule.** While it uses tools, the agent counts as a connected operator, which the brain needs before it drives by itself. After 15 s without a tool call (`RELAY_AGENT_IDLE_S`) the relay cancels the agent's goal and disconnects it. `wait_for_arrival` counts as a call, so an agent following its goal keeps it alive.
- **Crawl speed:** the relay switches the brain to crawl when the agent connects and with every goal.
- **Rate limit:** 6 motion commands per 10 s; 8 say / think / listen per 30 s.
- **Not offered:** raw sticks, Wi-Fi, calibration, navigator limits and map reset.
- **Log:** every goal, stop, spoken line, thought and transcript is written to the relay log with the agent's name.

Test: `python3 tests/relay_agent_test.py` runs the relay with a fake truck phone and checks auth, every tool and the safety rules.

## Security notes

- Every page, API and WebSocket needs a login. Agent tokens open `/mcp` only.
- Passwords are stored as PBKDF2-SHA256 hashes, and failed logins are limited to 10 per IP per 10 minutes.
- Cookies are HttpOnly, Secure and SameSite=Lax, and cross-site WebSocket origins are refused.
- Data lives in the `relay-data` volume: `users.json` plus `secret.key`, which signs sessions.
