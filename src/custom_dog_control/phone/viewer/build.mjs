// Export link transforms, literal URDF colors and mesh references.
// STL geometry stays in the canonical description package.
import { readFileSync, writeFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { resolve, relative } from 'node:path';
import { strict as assert } from 'node:assert';
import { gzipSync } from 'node:zlib';
import { build } from 'esbuild';
import { DOMParser, Document, Element } from 'linkedom';
import { Mesh, Matrix4, Vector3 } from 'three';
import URDFLoader from 'urdf-loader';

Object.assign(globalThis, { DOMParser, Document, Element });
const model = resolve(process.argv[2] || '../../../custom_dog_description');
const manifest = JSON.parse(readFileSync(resolve(model, 'config/model_manifest.json'), 'utf8')).model;
const order = manifest.sdk_joint_order;
// The phone diagnostic bit mask, URDF child links and PNG tiles share one order.
assert.deepEqual(order, ['FR', 'FL', 'RR', 'RL'].flatMap(leg =>
    ['hip', 'thigh', 'calf'].map(part => leg + '_' + part + '_joint')));
const loader = new URDFLoader();
loader.packages = {custom_dog_description: model};
loader.loadMeshCb = (path, manager, material, loaded) => {
    const mesh = relative(model, path);
    assert(/^meshes\/[a-zA-Z_]+\.STL$/.test(mesh));
    const stl = readFileSync(path);
    const faces = stl.readUInt32LE(80);
    assert.equal(stl.byteLength, 84 + 50 * faces, mesh);
    const integrity = 'sha256-' + createHash('sha256').update(stl).digest('base64');
    const object = new Mesh(undefined, material);
    object.userData = {mesh, faces, integrity};
    loaded(object);
};
const robot = loader.parse(readFileSync(resolve(model, manifest.canonical_urdf), 'utf8'));
robot.updateMatrixWorld();

const modelData = [], links = [];
function add(link, parent, joint) {
    const meshes = [];
    link.traverse(o => {
        if (o.isMesh && o.parent.parent === link) meshes.push(o);
    });
    assert.equal(meshes.length, 1);
    const mesh = meshes[0];
    assert(mesh.matrixWorld.equals(link.matrixWorld), 'Unexpected visual origin or scaling');
    const color = mesh.parent.urdfNode.querySelector('material > color');
    const rgba = color.getAttribute('rgba').trim().split(/\s+/).map(Number);
    assert(rgba.length === 4 && rgba.every(c => c >= 0 && c <= 1) && rgba[3] === 1);
    const slot = joint ? order.indexOf(joint.urdfName) : -1;
    const item = {...mesh.userData, rgba, parent, slot};
    if (joint) {
        assert.equal(joint.jointType, slot < 0 ? 'fixed' : 'revolute');
        if (slot >= 0) assert.equal(link.urdfName, order[slot].replace(/_joint$/, ''));
        item.local = joint.matrix.toArray();
        if (slot >= 0) item.axis = joint.axis.toArray();
    }
    const index = modelData.push(item) - 1;
    links.push(link);
    for (const child of link.children.filter(o => o.isURDFJoint)) {
        assert.equal(child.children.length, 1);
        add(child.children[0], index, child);
    }
}
add(robot, -1);
assert.equal(modelData.length, manifest.links);
assert.equal(modelData.length, Object.keys(robot.links).length);
assert.equal(new Set(modelData.map(item => item.mesh)).size, manifest.links);
assert.equal(modelData.filter(item => item.slot >= 0).length, 12);
console.log(modelData.length, 'meshes,', modelData.reduce((n, item) => n + item.faces, 0), 'triangles');

// Compare the compact forward kinematics against urdf-loader using
// asymmetric angles. Errors in leg order / axes can hide in a symmetric pose.
for (const sign of [1, -1]) {
    const angles = [0,1,2,3].flatMap(i => [sign * .08 * i, .8 + .05 * i, -1.55 + .03 * sign * i]);
    order.forEach((name, i) => robot.setJointValue(name, angles[i]));
    robot.updateMatrixWorld(true);
    const transforms = [];
    for (const [i, item] of modelData.entries()) {
        const pose = new Matrix4();
        if (item.parent >= 0) pose.copy(transforms[item.parent]).multiply(new Matrix4().fromArray(item.local));
        if (item.slot >= 0) {
            const axis = new Vector3().fromArray(item.axis);
            pose.multiply(new Matrix4().makeRotationAxis(axis, angles[item.slot]));
        }
        assert(pose.elements.every((v, j) => Math.abs(v - links[i].matrixWorld.elements[j]) < 1e-10), links[i].name);
        transforms.push(pose);
    }
}
const license = readFileSync('node_modules/three/LICENSE', 'utf8') +
    '\nModel upstream package.xml: Proprietary. Repository LICENSE.upstream follows.\n' +
    readFileSync(resolve(model, 'LICENSE.upstream'), 'utf8');
const worker = await build({
    entryPoints: ['stl-worker.js'], bundle: true, write: false, format: 'iife',
    minify: true, target: 'safari15',
});
const result = await build({
    entryPoints: ['viewer.js'], bundle: true, write: false, format: 'iife',
    minify: true, target: 'safari15',
    define: {DOG_MODEL: JSON.stringify(modelData), STL_WORKER: JSON.stringify(worker.outputFiles[0].text)},
    banner: {js: '/*! Built with build.mjs from custom_dog.urdf, source and attribution in viewer/README.md.\n' + license + '*/'},
});
const js = result.outputFiles[0].contents;
writeFileSync('robot.js', js);
console.log(js.length, 'bytes, gzip', gzipSync(js).length);
