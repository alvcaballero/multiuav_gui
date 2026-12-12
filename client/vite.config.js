import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import svgr from 'vite-plugin-svgr';
import { VitePWA } from 'vite-plugin-pwa';
import { viteStaticCopy } from 'vite-plugin-static-copy';

export default defineConfig(({ mode }) => ({
  server: {
    port: 3000,
    watch: {
      // Vite already ignores .git and node_modules; `build/` is the production output
      // (thousands of files that never feed the dev server) and each watched file costs
      // an inotify watch (ENOSPC when the system limit runs out).
      ignored: ['**/build/**'],
    },
    proxy: {
      '/api/socket': 'ws://localhost:4000',
      '/api': 'http://localhost:4000',
    },
  },
  define: {
    // Some deps (e.g. react-draggable, used by react-rnd) read
    // process.env.NODE_ENV directly; Vite doesn't polyfill `process` in the
    // browser, so without this it throws ReferenceError: process is not defined.
    'process.env.NODE_ENV': JSON.stringify(mode),
  },
  build: {
    outDir: 'build',
    target: 'es2022',
    // Vite 8 bundles with Rolldown: `manualChunks` is deprecated in favour of `codeSplitting.groups`.
    rolldownOptions: {
      output: {
        codeSplitting: {
          groups: [
            {
              name: 'vendor-react',
              test: /node_modules\/(react|react-dom|react-redux|@reduxjs)\//,
            },
            { name: 'vendor-mui', test: /node_modules\/(@mui|@emotion|tss-react)\// },
            {
              name: 'vendor-map',
              test: /node_modules\/(maplibre-gl|@maplibre|@mapbox\/mapbox-gl-draw|@mapbox\/mapbox-gl-rtl-text)\//,
            },
          ],
        },
      },
    },
  },
  oxc: {
    target: 'es2022',
  },
  optimizeDeps: {
    // maplibre-gl v6 spawns its worker as a separate module file, resolved relative to
    // `import.meta.url`. Pre-bundling rewrites that URL into node_modules/.vite/deps,
    // where `maplibre-gl-worker.mjs` does not exist, so the worker silently never starts
    // and every GeoJSON source stays unprocessed — data present, nothing ever rendered.
    // Serving the package from its own directory keeps the worker URL resolvable.
    exclude: ['maplibre-gl'],
  },
  plugins: [
    svgr(),
    react(),
    VitePWA({
      includeAssets: ['favicon.ico'],
      workbox: {
        navigateFallbackDenylist: [/^\/api/],
        maximumFileSizeToCacheInBytes: 10 * 1024 * 1024,
        // `mjs`: maplibre's worker, so the map also starts offline
        globPatterns: ['**/*.{js,mjs,css,html,woff,woff2,mp3}'],
      },
      manifest: {
        name: 'Drone Control Panel',
        short_name: 'DCP',
        description: 'A control panel for managing drone operations',
        theme_color: '#ffffff',
        icons: [
          {
            src: 'logo192.png',
            sizes: '192x192',
            type: 'image/png',
          },
          {
            src: 'logo512.png',
            sizes: '512x512',
            type: 'image/png',
          },
        ],
      },
    }),
    viteStaticCopy({
      targets: [
        { src: 'node_modules/@mapbox/mapbox-gl-rtl-text/dist/mapbox-gl-rtl-text.js', dest: '' },
        // maplibre-gl v6 starts its worker from `new URL('./maplibre-gl-worker.mjs', import.meta.url)`,
        // i.e. next to the chunk that holds maplibre (`assets/`). Nothing imports that file statically,
        // so the bundler never emits it: without these copies the production build loads the map but
        // never processes a GeoJSON source (nothing is drawn, no error). The worker imports
        // `./maplibre-gl-shared.mjs`, so both travel together. `optimizeDeps.exclude` only covers dev.
        {
          src: [
            'node_modules/maplibre-gl/dist/maplibre-gl-worker.mjs',
            'node_modules/maplibre-gl/dist/maplibre-gl-shared.mjs',
          ],
          dest: 'assets',
          // without this the plugin keeps the folders: assets/node_modules/maplibre-gl/dist/…
          rename: { stripBase: true },
        },
      ],
    }),
  ],
}));
