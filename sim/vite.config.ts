import { cloudflare } from "@cloudflare/vite-plugin";
import tailwindcss from "@tailwindcss/vite";
import react from "@vitejs/plugin-react";
import { defineConfig } from "vite";

function vendorChunk(id: string): string | undefined {
  if (id.includes("/src/lab/ui/LabDataGrid")) return "lab-datagrid";
  if (!id.includes("node_modules")) return undefined;
  if (id.includes("/node_modules/echarts/") || id.includes("/node_modules/zrender/")) {
    return "vendor-echarts";
  }
  if (id.includes("/node_modules/d3") || id.includes("/node_modules/internmap/")) {
    return "vendor-d3";
  }
  if (id.includes("/node_modules/sigma/") || id.includes("/node_modules/graphology")) {
    return "vendor-sigma";
  }
  if (id.includes("/node_modules/ag-grid-community/") || id.includes("/node_modules/ag-grid-react/")) {
    return "vendor-aggrid";
  }
  if (
    id.includes("/node_modules/three/") ||
    id.includes("/node_modules/@react-three/") ||
    id.includes("/node_modules/@takram/") ||
    id.includes("/node_modules/postprocessing/") ||
    id.includes("/node_modules/@newkrok/") ||
    id.includes("/node_modules/camera-controls/") ||
    id.includes("/node_modules/three-stdlib/") ||
    id.includes("/node_modules/three-mesh-bvh/") ||
    id.includes("/node_modules/three-noise/") ||
    id.includes("/node_modules/meshline/") ||
    id.includes("/node_modules/maath/")
  ) {
    return "vendor-three";
  }
  if (id.includes("/node_modules/katex/")) return "vendor-katex";
  if (id.includes("/node_modules/react/") || id.includes("/node_modules/react-dom/") || id.includes("/node_modules/scheduler/")) {
    return "vendor-react";
  }
  return undefined;
}

export default defineConfig({
  plugins: [tailwindcss(), react(), cloudflare({ viteEnvironment: { name: "worker" } })],
  server: {
    host: "127.0.0.1",
    port: 5174,
    strictPort: true,
  },
  build: {
    rollupOptions: {
      output: {
        manualChunks: vendorChunk,
      },
    },
  },
  environments: {
    worker: {
      build: {
        sourcemap: true,
        rollupOptions: {
          output: {
            manualChunks: undefined,
          },
        },
      },
    },
  },
});
