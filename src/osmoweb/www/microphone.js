/* Runs in the sound thread of the browser: the samples of the microphone in parts of 20 ms */
'use strict';

registerProcessor('microphone', class extends AudioWorkletProcessor {
	constructor() {
		super();
		this.part = new Float32Array(sampleRate / 50);
		this.filled = 0;
	}

	process(inputs) {
		for (const value of inputs[0][0] || []) {
			this.part[this.filled++] = value;
			if (this.filled < this.part.length) continue;
			this.port.postMessage(this.part);
			this.filled = 0;
		}
		return true;
	}
});
