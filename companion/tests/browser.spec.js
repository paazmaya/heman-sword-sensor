import { expect, test } from "@playwright/test";

function installBluetooth() {
  localStorage.setItem(
    "heman-sword-companion.profile.v2",
    JSON.stringify({
      version: 2,
      name: "Local",
      brightness: 21,
      color: [0, 0, 0],
      thrust_threshold: 222,
      impact_threshold: 444,
      sound_enabled: false,
    }),
  );
  const state = (window.fakeSword = { mode: "ok", writes: 0, disconnects: 0 });
  const device = Object.assign(new EventTarget(), { name: "Test Sword" });
  const characteristic = () => {
    const target = new EventTarget();
    target.startNotifications = async () => target;
    return target;
  };
  const command = characteristic();
  const information = {
    async readValue() {
      return new DataView(Uint8Array.of(1, 1, 0, 1, 0, 20, 0xef, 0, 0, 0, 0, 255).buffer);
    },
  };
  const packet = (kind, id, payload) => {
    const bytes = new Uint8Array(16);
    bytes.set([kind, payload.length, id[0], id[1], ...payload]);
    command.value = new DataView(bytes.buffer);
    command.dispatchEvent(new Event("characteristicvaluechanged"));
  };
  command.writeValueWithResponse = async (bytes) => {
    const [opcode, , low, high] = bytes;
    state.writes++;
    if (state.mode === "stuck-write") return new Promise(() => {});
    if (state.mode === "no-ack") {
      state.lateAck ??= () => packet(0x80, [low, high], [opcode, 0]);
      return;
    }
    if (state.mode === "reject") {
      packet(0x80, [low, high], [opcode, 4]);
      return;
    }
    if (opcode === 0x05) {
      packet(0x82, [low, high], [0, 0, 1, 77, 0xa0, 0x0f, 0x10, 0x27]);
    }
    packet(0x80, [low, high], [opcode, 0]);
  };
  const sensor = characteristic();
  const orientation = characteristic();
  orientation.startNotifications = async () => {
    if (state.mode === "setup-failure") throw new Error("Subscription failed");
    return orientation;
  };
  const pairing = characteristic();
  const chars = {
    "0003": sensor,
    "0004": pairing,
    "0006": command,
    "0007": orientation,
    "0008": information,
  };
  device.gatt = {
    connected: false,
    async connect() {
      this.connected = true;
      return this;
    },
    disconnect() {
      state.disconnects++;
      this.connected = false;
      device.dispatchEvent(new Event("gattserverdisconnected"));
    },
    async getPrimaryService() {
      return {
        async getCharacteristic(uuid) {
          return chars[uuid.slice(4, 8)];
        },
      };
    },
  };
  state.disconnect = () => device.gatt.disconnect();
  Object.defineProperty(navigator, "bluetooth", { value: { requestDevice: async () => device } });
}

test.beforeEach(async ({ page }) => {
  await page.addInitScript(installBluetooth);
  await page.goto("/");
});

async function connect(page) {
  await page.getByRole("button", { name: "Choose sword" }).click();
  await expect(page.getByText("Ready to control the sword.")).toBeVisible();
}

test("connection uses the device snapshot rather than saved drafts", async ({ page }) => {
  await connect(page);
  const brightness = page.getByRole("slider", { name: "Brightness" });
  await expect(brightness).toHaveValue("77");
  await expect(page.getByRole("spinbutton", { name: "Thrust" })).toHaveValue("4000");
  await expect(page.getByRole("spinbutton", { name: "Impact" })).toHaveValue("10000");

  await page.getByRole("button", { name: "Load local values as drafts" }).click();
  await expect(brightness).toHaveValue("21");
  await expect(
    page.getByText("Last device snapshot: brightness 77, thrust 4000, impact 10000"),
  ).toBeVisible();
});

test("failed discovery disconnects the device and allows another connection", async ({ page }) => {
  await page.evaluate(() => {
    window.fakeSword.mode = "setup-failure";
  });
  await page.getByRole("button", { name: "Choose sword" }).click();
  await expect(page.getByText("Subscription failed")).toBeVisible();
  await expect.poll(() => page.evaluate(() => window.fakeSword.disconnects)).toBe(1);

  await page.evaluate(() => {
    window.fakeSword.mode = "ok";
  });
  await connect(page);
});

test("stalled writes and late ACKs cannot block or complete the next command", async ({ page }) => {
  await connect(page);
  const save = page.getByRole("button", { name: "Save firmware profile" });
  for (const [mode, writes, error] of [
    ["stuck-write", 2, "BLE write timed out; command outcome is unknown"],
    ["no-ack", 3, "Firmware reply timed out; command outcome is unknown"],
  ]) {
    await test.step(`Recover from ${mode}`, async () => {
      await page.evaluate((mode) => {
        window.fakeSword.mode = mode;
      }, mode);
      await save.click();
      await expect.poll(() => page.evaluate(() => window.fakeSword.writes)).toBe(writes);
      await expect(save).toBeDisabled();
      await expect(page.getByText(error)).toBeVisible({ timeout: 7_500 });
      await expect(save).toBeEnabled();
    });
  }

  await save.click();
  await expect.poll(() => page.evaluate(() => window.fakeSword.writes)).toBe(4);
  await page.evaluate(() => window.fakeSword.lateAck());
  await expect(save).toBeDisabled();
  await page.evaluate(() => window.fakeSword.disconnect());
  await expect(page.getByText("No sword connected.")).toBeVisible();

  await page.evaluate(() => {
    window.fakeSword.mode = "reject";
  });
  await page.getByRole("button", { name: "Choose sword" }).click();
  await expect(page.getByText(/Firmware rejected command.*QueueOrStorageError/)).toBeVisible();
  await page.getByRole("button", { name: "Disconnect", exact: true }).click();
  await page.evaluate(() => {
    window.fakeSword.mode = "ok";
  });
  await connect(page);
});
