import {defineConfig} from "vite";

export default defineConfig({worker: {format: "es"}, optimizeDeps: {exclude: ["@mujoco/mujoco"]}});
