/** Answers on the browser's audio thread, which so has come past what it was told before (#69). */

declare function registerProcessor(name: string, processor: new () => object): void;
declare class AudioWorkletProcessor {
  readonly port: MessagePort;
}

class Echo extends AudioWorkletProcessor {
  constructor() {
    super();
    this.port.onmessage = (): void => {
      this.port.postMessage('here');
    };
  }

  process(): boolean {
    return false;
  }
}

registerProcessor('echo', Echo);
