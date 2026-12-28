import { defineConfig } from "@playwright/test";

const host = "127.0.0.1";
const port = "4173";
const baseURL = `http://${host}:${port}`;

export default defineConfig({
  testDir: ".",
  testMatch: "**/*.spec.js",
  use: {
    baseURL,
    browserName: "chromium",
    trace: "retain-on-failure",
    launchOptions: { executablePath: process.env.BROWSER_EXECUTABLE },
  },
  webServer: {
    command: "node serve-dist.js",
    env: { HOST: host, PORT: port },
    url: baseURL,
  },
});
