// The tuner of the browser build: Program.cs calls call(), and worker.js runs it.
const worker = new Worker(new URL("worker.js", import.meta.url), { type: "module" });
const waiting = new Map();
let calls = 0;
worker.onmessage = ({ data: { id, progress, reply } }) => {
  const w = waiting.get(id);
  if (reply === undefined) return w.progress(progress);
  waiting.delete(id);
  w.resolve(reply);
};

worker.onerror = (e) => { // the worker did not start: answer all waiting calls
  for (const w of waiting.values()) w.resolve(JSON.stringify({ error: "The tuner did not load. Reload the page.", details: e.message }));
  waiting.clear();
};

export function call(name, args, log, progress) {
  const bytes = log.byteLength ? log.slice() : null; // a copy: the view is valid only during this call
  const id = ++calls;
  return new Promise((resolve) => {
    waiting.set(id, { resolve, progress });
    worker.postMessage({ id, name, args, log: bytes }, bytes ? [bytes.buffer] : []);
  });
}
