import { readFile } from "node:fs/promises";
import { createServer } from "node:http";
import { extname, resolve, sep } from "node:path";

const dist = resolve(import.meta.dirname, "../dist");
const mime = {
  ".css": "text/css",
  ".html": "text/html",
  ".js": "text/javascript",
  ".wasm": "application/wasm",
  ".webmanifest": "application/manifest+json",
};

await readFile(resolve(dist, "index.html")).catch((error) => {
  if (error.code !== "ENOENT") throw error;
  throw new Error("Build the companion with `trunk build --release` before running Playwright.", {
    cause: error,
  });
});

createServer(async (request, response) => {
  const pathname = new URL(request.url, "http://localhost").pathname;
  const file = resolve(dist, `.${pathname === "/" ? "/index.html" : pathname}`);
  if (!file.startsWith(`${dist}${sep}`)) {
    response.writeHead(404).end();
    return;
  }
  try {
    const body = await readFile(file);
    response
      .writeHead(200, { "Content-Type": mime[extname(file)] ?? "application/octet-stream" })
      .end(body);
  } catch (error) {
    if (error.code !== "ENOENT") console.error(error);
    response.writeHead(error.code === "ENOENT" ? 404 : 500).end();
  }
}).listen(Number(process.env.PORT), process.env.HOST);
