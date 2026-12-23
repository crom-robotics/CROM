# crom_manager

Crom Manager, the console of CROM in a browser: `crom manager start`, `status` and `stop`.
The server (`server/`) is TypeScript for Node 18 or later, with no npm dependency, and is
compiled with the compiler that `crom_ts` keeps. The pages (`web/`) are React and Vite.

## Changing the pages

```
cd web
npm ci              # what package-lock.json says
npm run dev         # development server
npm run coverage    # tests, 90 % floor
npm run build       # web/dist, which is kept in the repository
```

The shapes of what `crom` answers come from `crom_ts/types/src/answers.ts`, and those of the
API from `server/src/protocol.ts`: the pages import both as types only, so nothing of them
is bundled.

Commit `web/dist` together with the change. The buildfarm never runs npm. CI rebuilds
`dist` from the lockfile and fails if it differs.

How to use it: [docs/manager.md](../docs/manager.md). Design: D-149 in
[docs/design.md](../docs/design.md).
