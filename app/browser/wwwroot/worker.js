// Runs the ardumorph Python package in Pyodide, off the main thread.
const ready = (async () => {
  const { loadPyodide } = await import("https://cdn.jsdelivr.net/pyodide/v314.0.8/full/pyodide.mjs"); // here, so that a failed download gives a message
  const [py, zip] = await Promise.all([loadPyodide(), fetch("ardumorph.zip").then((r) => r.arrayBuffer())]);
  await py.loadPackage("numpy");
  py.unpackArchive(zip, "zip");
  return { py, app: py.pyimport("ardumorph.app") }; // one module proxy for the life of the worker
})();

onmessage = async ({ data: { id, name, args, log } }) => {
  let py, app;
  try {
    ({ py, app } = await ready);
  } catch (e) {
    return postMessage({ id, reply: JSON.stringify({ error: "The tuner did not load. Check the internet connection, then reload the page.", details: String(e) }) });
  }
  try {
    if (log) {
      py.FS.writeFile("/tmp/log.bin", log);
      args = JSON.stringify([...JSON.parse(args), "/tmp/log.bin"]);
    }
    const progress = name === "tune" ? (x) => postMessage({ id, progress: x }) : undefined;
    postMessage({ id, reply: app.call(name, args, progress) });
  } catch (e) {
    postMessage({ id, reply: JSON.stringify({ error: "The tuner stopped with an error.", details: String(e) }) });
  } finally {
    if (log) try { py.FS.unlink("/tmp/log.bin"); } catch {} // a flight log can be tens of MB in the worker memory
  }
};
