// Orthographic, base-relative view. Positions and axes use the original
// URDF coordinate system, with no conversion to motor-side angles.
import { Matrix4 } from 'three/src/math/Matrix4.js';
import { Vector3 } from 'three/src/math/Vector3.js';

const model = DOG_MODEL;
const stand = Array(4).fill([0, .848642630032, -1.587837621853]).flat();
const view = new Matrix4().lookAt(new Vector3(.54, -.89, .28), new Vector3(), new Vector3(0, 0, 1)).transpose();

const vertex = `
attribute vec3 point, normal;
uniform mat4 pose;
uniform vec4 fit;
varying vec3 n, position;
void main() {
    vec3 p = (pose * vec4(point,1.)).xyz;
    gl_Position = vec4((p.xy-fit.xy)*fit.zw, -p.z, 1.);
    n = mat3(pose) * normal;
    position = p;
}`;
const fragment = `
precision highp float;
uniform vec4 rgba;
varying vec3 n, position;
void main() {
    vec3 a = normalize(n);
    vec3 light = vec3(-.55,.65,.85) - position;
    vec3 key = normalize(light);
    float diffuse = max(0., dot(a, key));
    float fill = max(0., dot(a, normalize(vec3(.81,.52,.25))));
    float gloss = pow(max(0.,dot(a, normalize(key+vec3(0.,0.,1.)))), 48.);
    float intensity = .94 / (.24 + .44*dot(light, light));
    float lighting = .30 + .57*intensity*diffuse + .32*fill;
    gl_FragColor = vec4(rgba.rgb * lighting + vec3(.13*gloss), rgba.a);
}`;

function compile(gl, program, type, source) {
    const shader = gl.createShader(type);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);
    gl.attachShader(program, shader);
    gl.deleteShader(shader);
}

window.createDogViewer = function createDogViewer(container, {onReady, onFailure} = {}) {
    const canvas = document.createElement('canvas');
    canvas.style.cssText = 'display:block;width:100%;height:100%;pointer-events:none';
    const gl = canvas.getContext('webgl', {alpha:true, antialias:true, powerPreference:'low-power'});
    if (!gl) {
        onFailure?.('WebGL unavailable');
        return null;
    }

    let active = true, closed = false, ready = false, request = 0, previousTime = 0;
    let observer, program, worker, pending = false, upload = null, offset = 0;
    let pose, fit, rgba;
    const joints = stand.slice(), nodes = [];
    const rotation = new Matrix4(), transform = new Float32Array(16);
    function cleanup() {
        if (closed) return;
        closed = true;
        cancelAnimationFrame(request);
        worker?.terminate();
        upload = null;
        observer?.disconnect();
        document.removeEventListener('visibilitychange', schedule);
        window.removeEventListener('resize', schedule);
        canvas.removeEventListener('webglcontextlost', fail);
        for (const {buffer} of nodes) gl.deleteBuffer(buffer);
        if (program) gl.deleteProgram(program);
        canvas.remove();
    }
    function fail(error) {
        if (closed) return;
        cleanup();
        onFailure?.(String(error));
    }

    function schedule() {
        if (!request && active && !closed && !document.hidden) request = requestAnimationFrame(draw);
    }

    // The worker transfers one link at a time. Upload at most ~2 MiB per
    // animation frame, then request the next file. No decoding in UI events.
    function load() {
        if (pending) return;
        if (!upload) {
            const {mesh, faces, integrity} = model[nodes.length];
            const url = new URL('viewer/' + mesh, document.baseURI).href;
            pending = true;
            worker.postMessage({url, faces, integrity});
            return;
        }
        if (offset === 0) {
            const item = model[nodes.length];
            const buffer = gl.createBuffer();
            nodes.push({
                slot: item.slot, parent: item.parent, matrix: new Matrix4(),
                local: item.local && new Matrix4().fromArray(item.local),
                axis: item.axis && new Vector3().fromArray(item.axis),
                rgba: new Float32Array(item.rgba), buffer, count: item.faces * 3,
            });
            gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
            gl.bufferData(gl.ARRAY_BUFFER, upload.byteLength, gl.STATIC_DRAW);
        }
        const chunk = upload.subarray(offset, offset + 524288);
        gl.bufferSubData(gl.ARRAY_BUFFER, offset * 4, chunk);
        offset += chunk.length;
        if (offset === upload.length) {
            if (gl.getError() !== gl.NO_ERROR) throw Error('STL upload failed');
            upload = null;
            offset = 0;
            if (nodes.length === model.length) worker.terminate();
        }
        schedule();
    }

    function drawMesh(item, color = item.rgba) {
        gl.uniformMatrix4fv(pose, false, item.matrix.toArray(transform));
        gl.uniform4fv(rgba, color);
        gl.bindBuffer(gl.ARRAY_BUFFER, item.buffer);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
        gl.drawArrays(gl.TRIANGLES, 0, item.count);
    }

    function drawModel() {
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        for (const item of nodes) drawMesh(item);
    }

    // Offline only. Keep the first pass depth for all 17 meshes, then draw
    // just one motor's child link where it won the depth test. The camera,
    // lighting, multisampling and clipping are identical to the poster's.
    function alertTiles() {
        if (closed || !ready) throw Error('Viewer must be ready for alert rendering');
        const sheet = document.createElement('canvas');
        const {width, height} = canvas;
        sheet.width = width * 4;
        sheet.height = height * 3;
        const ctx = sheet.getContext('2d');
        const red = new Float32Array([1.04, .12, .11, 1]);
        drawModel();
        gl.depthMask(false);
        gl.depthFunc(gl.EQUAL);
        try {
            for (const item of nodes) {
                if (item.slot < 0) continue;
                gl.clear(gl.COLOR_BUFFER_BIT);
                drawMesh(item, red);
                ctx.drawImage(canvas, width * (item.slot % 4), height * Math.floor(item.slot / 4));
            }
        } finally {
            gl.depthFunc(gl.LESS);
            gl.depthMask(true);
            drawModel();
        }
        if (gl.getError() !== gl.NO_ERROR) throw Error('Alert rendering failed');
        return sheet;
    }

    function draw(now) {
        request = 0;
        if (closed || !active || document.hidden) return;
        if (upload || nodes.length < model.length) {
            try { load(); } catch (error) { fail(error); }
            return;
        }
        if (now - previousTime < 100) { schedule(); return; }
        previousTime = now;
        const w = container.clientWidth, h = container.clientHeight;
        if (!w || !h) return;
        const scale = Math.min(devicePixelRatio || 1, 2, 880/w, 560/h);
        const width = Math.round(w*scale), height = Math.round(h*scale);
        if (canvas.width !== width) canvas.width = width;
        if (canvas.height !== height) canvas.height = height;
        gl.viewport(0, 0, width, height);
        // Keep the body fixed unless long extensions would clip the legs.
        let halfW = .38, halfH = .27;
        for (const {matrix, parent, slot, local, axis} of nodes) {
            if (parent === -1) matrix.copy(view);
            else matrix.multiplyMatrices(nodes[parent].matrix, local);
            if (slot >= 0) matrix.multiply(rotation.makeRotationAxis(axis, joints[slot]));
            const m = matrix.elements;
            halfW = Math.max(halfW, Math.abs(m[12]+.060)+.045);
            halfH = Math.max(halfH, Math.abs(m[13]+.138)+.045);
        }
        const scaleFit = Math.min(w/halfW, h/halfH);
        gl.uniform4f(fit, -.060, -.138, scaleFit/w, scaleFit/h);
        drawModel();
        if (!ready) {
            if (gl.getError() !== gl.NO_ERROR) { fail('WebGL draw failed'); return; }
            ready = true;
            onReady?.();
        }
    }

    try {
        program = gl.createProgram();
        compile(gl, program, gl.VERTEX_SHADER, vertex);
        compile(gl, program, gl.FRAGMENT_SHADER, fragment);
        gl.bindAttribLocation(program, 0, 'point');
        gl.bindAttribLocation(program, 1, 'normal');
        gl.linkProgram(program);
        if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
        gl.useProgram(program);
        gl.enableVertexAttribArray(0);
        gl.enableVertexAttribArray(1);
        gl.enable(gl.DEPTH_TEST);
        pose = gl.getUniformLocation(program, 'pose');
        rgba = gl.getUniformLocation(program, 'rgba');
        fit = gl.getUniformLocation(program, 'fit');
        const workerUrl = URL.createObjectURL(new Blob([STL_WORKER], {type:'text/javascript'}));
        try { worker = new Worker(workerUrl); } finally { URL.revokeObjectURL(workerUrl); }
        worker.onerror = fail;
        worker.onmessage = ({data}) => {
            if (closed) return;
            if (data.error) { fail(data.error); return; }
            upload = data.vertices;
            pending = false;
            schedule();
        };
        canvas.addEventListener('webglcontextlost', fail);
        document.addEventListener('visibilitychange', schedule);
        window.addEventListener('resize', schedule);
        if (window.ResizeObserver) {
            observer = new ResizeObserver(schedule);
            observer.observe(container);
        }
        container.appendChild(canvas);
        schedule();
    } catch (error) {
        fail(error);
        return null;
    }
    return {
        alertTiles,
        setJoints(values) {
            if (values === null) values = stand;
            if (closed || values?.length !== 12 || !joints.every((_,i) => Number.isFinite(values[i]))) return;
            if (joints.every((x,i) => x === values[i])) return;
            for (let i = 0; i < 12; i++) joints[i] = values[i];
            schedule();
        },
        setActive(value) {
            active = Boolean(value);
            schedule();
        },
        dispose: cleanup,
    };
};
