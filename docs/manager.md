# Crom Manager

Crom Manager is the console of CROM in a browser. It is off until you start it, runs on your
own computer, and is reached only from it.

This first version starts, stops and secures the console, and shows the console itself. The
views of the system (graph, components, timings, rewiring, deployments) are coming in the
next versions.

## Start, look, stop

```
$ crom manager start
Crom Manager is running: open this address in a browser
  http://127.0.0.1:7420/?token=bTqvC1wHrzt6LmnbUS6Boud3WeCkakyN7GRBoSmTkzE
Stop it with: crom manager stop
```

`start` returns as soon as the server listens; the server goes on in the background. Open
the address in any browser. If Crom Manager is already running, `start` prints the address
it already has.

| Command | What it does |
|---|---|
| `crom manager start [--port N] [--host H]` | Starts it and prints the address. It tries port 7420, or a free one if that one is taken; `--port N` asks for that port only (0: any free one). `--host`: `127.0.0.1` (default), `::1` or `localhost` |
| `crom manager status [--json]` | Says whether it runs, and its address. `--json`: `{"version": 1, "running", "answering", "url", "pid", "started_ms"}` |
| `crom manager stop [--timeout T]` | Stops it. If it has not left after `T` (10 s by default; `2.5`, `500ms`, `1min`), it is killed |

There is one Crom Manager per user. It writes down where it runs in
`$XDG_RUNTIME_DIR/crom/manager.json`; if the server is gone, `status` and `start` notice it
and clean up. What the server writes goes to `manager.log`, next to that file.

## Who can open it

- **Only from this computer.** It listens on `127.0.0.1` (or `::1`). To use it from another
  computer, forward the port over ssh, and open the address there:
  `ssh -L 7420:127.0.0.1:7420 operator-pc`.
- **Only with the token.** The address carries a secret token. Opening it starts a session
  in that browser (a cookie), and the token is removed from the address bar. Without the
  token, the pages and the API answer 401. Only you can read the token:
  `crom manager status` prints it again. Each start makes a new token.
- **Only under its own name.** Requests whose `Host` is not the server's own address are
  refused. That stops a web page from reaching it under another name (DNS rebinding).
  Changes are accepted only from the console's own pages (`Origin`).
- **Nothing from elsewhere.** The pages load nothing from the network and cannot be shown
  inside another site.
- **Programs.** A program can use the token as `Authorization: Bearer <token>`.

## Light and dark

The console follows the system's theme. The button at the top right cycles through system,
light and dark, and the browser remembers the choice.

## API

| Request | Answer |
|---|---|
| `GET /api/v1/manager` | `{"version": 1, "manager", "instance", "pid", "started_ms", "node", "domain"}`: the server itself (never its token) |
| `GET /api/v1/events` | Server-Sent Events: `manager` (the same object) on connecting, then what changes. At most 16 pages at once |

Errors are `{"version": 1, "error": "<why>"}`, with the HTTP status.

## Packaging

The package is `crom_manager`, and it needs Node 18 or later. The server uses nothing but
Node itself. The pages are built with React and Vite from `crom_manager/web`
(`npm ci && npm run build`), and the result, `web/dist`, is kept in the repository: building
the package never fetches anything. CI checks that `web/dist` is what the lockfile builds.
The licences of the bundled packages are in `THIRD_PARTY_LICENSES.txt`, installed with the
pages.
