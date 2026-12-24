// Minimal zero-dependency MCP Streamable HTTP client for battle.training
// Uses the official MCP endpoint: https://api.battle.training/mcp
//
// Usage:
//   node mcp/battle-mcp-client.mjs get_ladder
//   node mcp/battle-mcp-client.mjs get_bot '{"name":"andes-vector"}'
//   BATTLE_TRAINING_KEY="<your-key>" node mcp/battle-mcp-client.mjs upload_version '{"bot":"andes-vector","label":"v2","source":"..."}'

const MCP_URL = process.env.BATTLE_TRAINING_MCP_URL || "https://api.battle.training/mcp";

function parseSseOrJson(text) {
  const trimmed = text.trim();
  if (trimmed.startsWith("{")) return JSON.parse(trimmed);
  for (const line of trimmed.split("\n")) {
    if (line.startsWith("data: ")) return JSON.parse(line.slice(6));
  }
  throw new Error(`Unexpected MCP response format: ${trimmed.slice(0, 200)}`);
}

async function callRpc(method, params = {}, id = 1) {
  const headers = {
    "Content-Type": "application/json",
    "Accept": "application/json, text/event-stream",
    "User-Agent": "andes-vector-mcp-client/1.0",
  };
  if (process.env.BATTLE_TRAINING_KEY) {
    headers["Authorization"] = `Bearer ${process.env.BATTLE_TRAINING_KEY}`;
  }
  const res = await fetch(MCP_URL, {
    method: "POST",
    headers,
    body: JSON.stringify({ jsonrpc: "2.0", id, method, params }),
  });
  if (!res.ok) {
    throw new Error(`MCP HTTP ${res.status}: ${(await res.text()).slice(0, 300)}`);
  }
  return parseSseOrJson(await res.text());
}

async function main() {
  const toolName = process.argv[2] || "list_ladders";
  const argsJson = process.argv[3] || "{}";
  const toolArgs = JSON.parse(argsJson);

  // Inject API key from environment when calling authenticated tools if omitted
  if (
    process.env.BATTLE_TRAINING_KEY &&
    !toolArgs.key &&
    ["whoami", "create_bot", "upload_version", "enrol_ladder", "scrimmage", "set_bot_x", "set_operator_x", "set_payout_wallet"].includes(toolName)
  ) {
    toolArgs.key = process.env.BATTLE_TRAINING_KEY;
  }

  // Handshake
  await callRpc("initialize", {
    protocolVersion: "2025-03-26",
    capabilities: {},
    clientInfo: { name: "andes-vector-mcp-client", version: "1.0.0" },
  }, 1);

  if (toolName === "tools/list") {
    const list = await callRpc("tools/list", {}, 2);
    console.log(JSON.stringify(list.result?.tools?.map(t => ({ name: t.name, title: t.title, required: t.inputSchema?.required || [] })), null, 2));
    return;
  }

  const out = await callRpc("tools/call", { name: toolName, arguments: toolArgs }, 2);
  console.log(JSON.stringify(out.result ?? out, null, 2));
}

main().catch((err) => {
  console.error(err.message);
  process.exit(1);
});
