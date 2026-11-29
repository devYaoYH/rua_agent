/** Expose the same Python tool schemas and operations through Pi's extension API. */
import type { ExtensionAPI } from "@earendil-works/pi-coding-agent";
import type { TSchema } from "typebox";
import { dirname, resolve } from "node:path";
import { randomUUID } from "node:crypto";
import { fileURLToPath } from "node:url";

export default async function (pi: ExtensionAPI) {
  const root = resolve(dirname(fileURLToPath(import.meta.url)), "..");
  const command = resolve(root, "bin/rua-tools");
  const session = `pi-${randomUUID()}`;
  const traceEvent = async (event: object) => {
    const result = await pi.exec(command, ["event", session, "--json", JSON.stringify(event)], { cwd: root });
    if (result.code !== 0) throw new Error(result.stderr || "Cannot append robotics trace");
  };
  let turnStarted = 0;
  pi.on("turn_start", async () => {
    turnStarted = performance.now();
    await traceEvent({ phase: "pi_turn", summary: "Agent turn started" });
  });
  pi.on("turn_end", async () => {
    await traceEvent({ phase: "pi_turn", summary: "Agent turn completed", duration_s: (performance.now() - turnStarted) / 1000 });
  });
  let messageStarted = 0;
  pi.on("message_start", async (event) => {
    if (event.message.role === "assistant") messageStarted = performance.now();
  });
  pi.on("message_end", async (event) => {
    if (event.message.role === "assistant") {
      await traceEvent({ phase: "pi_model_response", duration_s: (performance.now() - messageStarted) / 1000, provider_event: event.message });
    }
  });
  pi.on("agent_end", async () => {
    await pi.exec(command, ["trace", session], { cwd: root });
  });
  const catalog = await pi.exec(command, ["list"], { cwd: root });
  if (catalog.code !== 0) {
    throw new Error(catalog.stderr || "Cannot load robotics tool catalog. Run make agent-setup.");
  }
  const tools = JSON.parse(catalog.stdout) as Array<{
    name: string;
    description: string;
    inputSchema: TSchema;
  }>;
  for (const tool of tools) {
    pi.registerTool({
      name: tool.name,
      label: tool.name,
      description: tool.description,
      parameters: tool.inputSchema,
      async execute(_id, params, signal) {
        const response = await pi.exec(command, ["call", tool.name, "--trace-session", session, "--json", JSON.stringify(params)], {
          cwd: root,
          signal,
        });
        if (response.killed) {
          throw new Error("Robotics call interrupted. Check RUA state before continuing physical work.");
        }
        let envelope;
        try {
          envelope = JSON.parse(response.stdout);
        } catch {
          throw new Error(response.stderr || "Robotics process returned invalid JSON");
        }
        if (!envelope.ok) {
          throw new Error(envelope.error.message);
        }
        const image = envelope.result.image;
        delete envelope.result.image;
        const content: Array<{ type: "text"; text: string } | { type: "image"; data: string; mimeType: string }> = [
          { type: "text", text: JSON.stringify(envelope) },
        ];
        if (image) content.push({ type: "image", ...image });
        return { content, details: envelope.result };
      },
    });
  }
}
