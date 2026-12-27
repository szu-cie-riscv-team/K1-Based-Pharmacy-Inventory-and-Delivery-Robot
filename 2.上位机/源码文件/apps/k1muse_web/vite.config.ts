import { defineConfig } from "vite";
export default defineConfig({
  base: "./",
  build: { outDir: "../../ros2_ws/src/k1muse_web/web", emptyOutDir: true }
});
