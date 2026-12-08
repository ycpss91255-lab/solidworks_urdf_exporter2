# Bundled editor dependencies

The editor's import map in `../index.html` points to these versioned directories.
The modules are unmodified copies from the pinned npm releases. Only the modules
used by the editor and their transitive imports are included.

- [Three.js 0.160.0](https://registry.npmjs.org/three/-/three-0.160.0.tgz), MIT.
  The license is included in the npm archive.
- [urdf-loader 0.12.7](https://registry.npmjs.org/urdf-loader/-/urdf-loader-0.12.7.tgz),
  Apache-2.0. The npm archive omits the license, which is copied from the
  [matching upstream tag](https://github.com/gkjohnson/urdf-loaders/blob/v0.12.7/LICENSE).

When updating a dependency, keep the upstream directory layout, refresh the
license and transitive module files, and update the import map. The offline
browser regression in `tests/e2e/verify_offline.mjs` checks that the module
graph loads without external access.
