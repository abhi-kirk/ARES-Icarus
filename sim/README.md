# Icarus-S

The public side of Icarus, at [icarus-arc.com](https://icarus-arc.com). One argument, told in scenes: how a rocket comes down.

A scene is a picture you can move and a chart drawn from the same samples. The page holds the numbers. Ask opens over the picture. The writing stays put. A reply can move the time, or ask for a series that is already in the buffer. It does not invent rows.

## Rocket Dynamics

Twelve chapters, one clock. The state is the first four scenes.

The spring. A mass hangs from a spring with the damper open. Height from the rest point is the state, and the rate is how fast that height is changing. At the top of the swing, and again at the bottom, the mass turns around and the rate is zero.

The step. The spring force sets the rate, and each step adds that rate times the time step before holding the new height. The wire box is the true height and the gold mass is the step. A coarse step feeds energy in, so the gold mass swings wider.

The burn. Thrust stays constant while the tank empties, so the acceleration climbs, and at four seconds the thrust stops.

The engine. The command jumps and the engine follows, but the thrust cannot pass 50 N.

Under the title, that column scrolls: the equations, then an Icarus Q&A card with beginner, intermediate, and advanced questions. A typed answer is graded by Grok. Ask can move the time or plot a series. When the reader asks for help with a card question, Ask explains it and says whether an answer they offer holds.

Play runs that clock in real time. The live chart draws only as far as the picture has gone. A chart the conversation asks for draws the whole run, with the same time marked.

The home page is the name, the two doors, and a vertical takeoff and landing beside them. The booster leaves the top of the screen and comes back to the pad. Both doors open. Rocket Dynamics continues from this page through the loop, the frequency, the turn, the vehicle, the best descent, the propellant, the loads, the fatigue, the Weibull, the systems, and the diagnostics.

The questions and Ask call the Worker. The Grok key is the secret `GROK_API_KEY`. The page gets a one-hour cookie from `POST /api/session` after a Turnstile check, signed with `ICARUS_SESSION_SECRET`. `/api/tutor`, `/api/chat`, and `/api/flight` refuse a call that does not carry it. There is no login. The caps for Asks, questions, landings, feedback, and the daily Grok total are in `src/allowance.ts`. One landing runs at a time. Feedback in the top bar posts the note and an optional email to `POST /api/feedback`. The Worker stores that row in Supabase and the page does not show it again. The Worker secrets are `SUPABASE_URL`, `SUPABASE_PUBLISHABLE_KEY`, and `SUPABASE_FEEDBACK_KEY`. The last one is a token for the `icarus_writer` role in the Astra database, which can insert into `icarus_feedback` and cannot read. Page views go to Cloudflare Web Analytics. An Ask, a question, or a landing that passes the cap writes one count to the `icarus_api` dataset, apart from those page views. The pages refuse to be framed. Scripts are limited to this site, the Turnstile check, and the analytics beacon.

## Simulator

Earth opens on the climb that starts when the booster leaves: 100 km, 2.0 km/s, flight path 23.5°, with 5,000 kg of fuel. The booster starts stacked on the tail and slides straight aft over the first 12 seconds. The plume is the same jet as the landing. The engine cuts off near 200 km and 7,700 m/s. Return is the fall from 120 km at 7.6 km/s. The windward side takes the air until 2 km/s, then the nose swings onto the velocity, the engines light, and the hop laws finish the landing. Landing is that hop on its own. Drop starts over the pad. Divert starts 70 m downrange and 40 m to the side. The Moon is that divert, with no air and a pad that stays put. PID, MPC, and SCvx fly the landing. The climb and the return play recorded flights, because a request from the page is still clamped into a hop.

The left panel is the case. The right panel is the plots. On the climb and the return the top plot is altitude in kilometers, and the return also draws the heat rate, sqrt(rho) times speed cubed. The landing plots stay in meters: altitude, range, thrust, and vertical speed. Drag the picture to look around. Scroll zooms. Command-drag, Shift-drag, and the right button pan.

## Lab

`/lab` reads the flight catalog from `GET /api/lab/flights` and each series from `GET /api/lab/flights/:id/series`. D1 holds the catalog, R2 holds the compact 1 Hz JSON, and a private row stays hidden until Cloudflare Access verifies. Locally, run `python3 .cache/export_lab_fleet.py` and then `node scripts/seed_lab_local.mjs --all` after the landing-cloud export sits in `.cache/flight-records-export/`. `--limit N` seeds a short Falcon subset for a smoke check. The default seed marks those rows private. Set `LAB_DEV_BYPASS_AUTH=1` in `.dev.vars` only on this laptop when you need the private catalog without an Access JWT.

## Run

From this folder, `npm run dev` serves http://127.0.0.1:5174/. Copy `.dev.vars.example` to `.dev.vars` and fill in `GROK_API_KEY`, `ICARUS_SESSION_SECRET`, `FLIGHT_TOKEN`, the Turnstile keys, and the Supabase keys, or Ask, the questions, and a live landing will not answer. `node scripts/smoke_dynamics.mjs` visits all 12 chapters, 53 ready scenes, and `/lab` on desktop and 390 px mobile and exits non-zero on JS, WebGL, chart, or overflow failures. A push to `main` deploys the site. GitHub Actions builds this folder and runs Wrangler against the config the build writes under `dist/`.
