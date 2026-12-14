---
name: sync-traccar
description: Use when the user wants to update the client's dependencies or toolchain (Vite, ESLint, MUI, React...), or to port something from traccar-web, "sync with traccar", or to resolve a conflict "the way traccar does it". Walks the client/ package.json, vite.config.js and eslint.config.js against traccar-web and lists the traps already hit.
---

# Sync client/ with traccar-web

`client/` follows [traccar-web](https://github.com/traccar/traccar-web): bump to its versions and fix breakages the
way it did. Where it lives in this machine: `TRACCAR_WEB_DIR` in `infra/local.env`. If the variable is missing or the
folder does not exist, ASK; do not search the disk (CLAUDE.md rule 6).

## 1. Compare

```bash
cd "$TRACCAR_WEB_DIR" && git log -1 --format='%h %cd %s'        # which traccar-web state is it
bat -p package.json vite.config.js eslint.config.js
```

Read the same three files in `client/` and list what differs. Decide per line:

- **Take traccar's**: versions of the toolchain (vite, eslint, prettier, plugins, globals) and of shared libs (MUI,
  React, RTK, recharts, dayjs, tss-react, emotion).
- **Keep ours, it is ahead or its own**: `maplibre-gl` (6.x), `react-router-dom`, `@eslint-react`, `three` / R3F,
  notistack, markdown, yaml, `@watergis/maplibre-gl-export`, `@maplibre/maplibre-gl-geocoder`.
- **Differs on purpose**: `@vitejs/plugin-react` where traccar still uses `plugin-react-swc` (Vite 8 says SWC is not
  needed); proxy targets; PWA manifest; `manualChunks`/`codeSplitting` groups; `optimizeDeps.exclude`.

To port code (a map layer, a component), `rg` it in traccar-web's `src/` first; `client/CLAUDE.md` › Origin explains
how the map layer was adapted. Do NOT copy traccar's i18n keys (`sharedName`, ...): this UI writes plain English.

## 2. Apply

```bash
cd client && source ~/.nvm/nvm.sh && nvm use      # Node from .nvmrc (>= 22); the shell default is 20
rm -rf node_modules && pnpm install               # on a major bump; otherwise pnpm install
pnpm exec eslint .
```

Edit `package.json`, `vite.config.js`, `eslint.config.js` with the Edit tool, never with sd/sed. `eslint --fix` is fine
only for what it can fix without reading the code. If the bump removes a lint plugin, fix what it used to hide
(it hid 61 dead `import React` once) the way traccar's code does it.

## 3. Verify BOTH modes. Dev passing proves nothing about the build

The user runs the builds (never run `pnpm build` yourself unless asked); tell them to do:

```bash
pnpm start                       # dev
pnpm build && pnpm preview       # production, :4173
```

and to look at the **map with missions and geofences drawn**, not only the console: the failures below draw nothing and
print nothing. After a build an old service worker may serve the previous one: hard reload.

## Traps already hit

- **maplibre v6 worker.** It starts from `new URL('./maplibre-gl-worker.mjs', import.meta.url)`, a file next to the
  chunk, which nothing imports. Dev: `optimizeDeps.exclude: ['maplibre-gl']`. Build: `viteStaticCopy` copies
  `maplibre-gl-worker.mjs` + `maplibre-gl-shared.mjs` to `assets` with `rename: { stripBase: true }` (without it
  the plugin keeps `node_modules/...` in the path), and `mjs` is in the PWA `globPatterns`. A bump of maplibre or of
  `vite-plugin-static-copy` can break any of those.
- **Vite 8 = Rolldown.** `rollupOptions.manualChunks` is `rolldownOptions.output.codeSplitting.groups`; `esbuild` and
  `optimizeDeps.esbuildOptions` are `oxc` / `rolldownOptions`. Check the dev server prints no deprecation for them.
- **Node.** `vite-plugin-static-copy` 4 and ESLint 10 need Node >= 22. `pnpm install` on 20 only warns (unsupported engine).
- **pnpm.** A new dependency with an install script must be approved (`pnpm approve-builds <pkg>`) or it installs
  without its binary. Peer warnings for `react` (`@react-three/fiber` wants `<19.3`, `react-swipe-button` wants 15/16)
  are known and harmless; npm hid them with `legacy-peer-deps`, which is gone.
- **`build/` is gitignored**: `fd` and `eza` list nothing in it without `-I`.
- **Map blank in `preview` after a bump**: first check `eza build/assets | rg maplibre` (the `build/` folder is
  ignored, so `fd -I`) shows the two `.mjs` loose in `assets/`, not under `assets/node_modules/`.

## 4. Close

Commit apart, in this order: `build(client)` for `package.json` + lockfile + configs, `refactor(client)` for the code the
bump forced, `docs(client)` if `client/CLAUDE.md` or the root `CLAUDE.md` mention a version. Conventional commits, no
AI attribution. Other sessions may have uncommitted files in the tree: stage by path, never `git add -A`, no `git stash`.
Then update the memory `project_client_deps_follow_traccar.md` with the date and what is still unverified.
