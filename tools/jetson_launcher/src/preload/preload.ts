import { contextBridge, ipcRenderer } from "electron";
import type { JlApi } from "../core/api";

const api: JlApi = {
  platform: process.platform,
  profiles: {
    list: () => ipcRenderer.invoke("profiles:list"),
    save: (p) => ipcRenderer.invoke("profiles:save", p),
    remove: (id) => ipcRenderer.invoke("profiles:remove", id),
    pickKey: () => ipcRenderer.invoke("profiles:pickKey"),
  },
  connect: (id, pass) => ipcRenderer.invoke("connect", id, pass),
  disconnect: () => ipcRenderer.invoke("disconnect"),
  quit: () => ipcRenderer.send("app:quit"),
  check: (host, port, lanHost) => ipcRenderer.invoke("check", host, port, lanHost),
  onWebUrl: (cb) => void ipcRenderer.on("web-url", (_e, u) => cb(u)),
  onStatus: (cb) => void ipcRenderer.on("status", (_e, s) => cb(s)),
  onSessionEnded: (cb) => void ipcRenderer.on("session-ended", (_e, s) => cb(s)),
  onHostKey: (cb) => void ipcRenderer.on("hostkey-ask", (_e, q) => cb(q)),
  answerHostKey: (id, ok) => ipcRenderer.send("hostkey-answer", id, ok),
  session: {
    start: (profileId, presetId, opts) => ipcRenderer.invoke("session:start", profileId, presetId, opts),
    stop: (name) => ipcRenderer.invoke("session:stop", name),
    kill: (name) => ipcRenderer.invoke("session:kill", name),
  },
  nomachine: (on) => ipcRenderer.invoke("nomachine", on),
  term: {
    open: (o) => ipcRenderer.invoke("term:open", o),
    write: (id, d) => ipcRenderer.send("term:write", id, d),
    resize: (id, c, r) => ipcRenderer.send("term:resize", id, c, r),
    close: (id) => ipcRenderer.send("term:close", id),
    onData: (cb) => void ipcRenderer.on("term-data", (_e, id, d) => cb(id, d)),
    onExit: (cb) => void ipcRenderer.on("term-exit", (_e, id) => cb(id)),
  },
  web: {
    show: (b) => ipcRenderer.send("web:show", b),
    hide: () => ipcRenderer.send("web:hide"),
    reload: () => ipcRenderer.send("web:reload"),
    setPath: (p) => ipcRenderer.send("web:path", p),
  },
};

contextBridge.exposeInMainWorld("jl", api);
