export const wasmBrowserInstantiate = async (wasmModuleUrl, importObject) => {
  let response = undefined;
  if(!importObject) {
    importObject = { env: { memory: new WebAssembly.Memory({ initial: 1 }), abort: () => console.log('Abort!') } };
  }
  /* streaming needs the server to send application/wasm: a plain fetch works with any type */
  if(WebAssembly.instantiateStreaming) response = await WebAssembly.instantiateStreaming(fetch(wasmModuleUrl), importObject).catch(() => undefined);

  if(!response) {
    const fetchAndInstantiateTask = async () => {
      const wasmArrayBuffer = await fetch(wasmModuleUrl).then(response => response.arrayBuffer());
      return WebAssembly.instantiate(wasmArrayBuffer, importObject);
    };
    response = await fetchAndInstantiateTask();
  }
  return response;
};
