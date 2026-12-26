// Each STL face stores its normal and three vertices as 12 little-endian
// float32 values. Repeat the file normal on each vertex, with no smoothing,
// welding, rescaling or recomputation. Only one link is decoded at a time.
self.onmessage = async ({data:{url, faces, integrity}}) => {
    try {
        const response = await fetch(url, {mode:'same-origin', redirect:'error', integrity});
        if (!response.ok) throw Error('Mesh unavailable: ' + response.status);
        const file = new DataView(await response.arrayBuffer());
        if (file.byteLength !== 84 + 50 * faces || file.getUint32(80, true) !== faces) {
            throw Error('Unexpected binary STL size');
        }
        const vertices = new Float32Array(faces * 18);
        for (let face = 0, dest = 0; face < faces; face++) {
            const offset = 84 + 50 * face;
            for (let j = 1; j <= 3; j++) {
                for (let k = 0; k < 3; k++) {
                    vertices[dest++] = file.getFloat32(offset + 12*j + 4*k, true);
                }
                for (let k = 0; k < 3; k++) {
                    vertices[dest++] = file.getFloat32(offset + 4*k, true);
                }
            }
        }
        self.postMessage({vertices}, [vertices.buffer]);
    } catch (error) {
        self.postMessage({error:String(error)});
    }
};
