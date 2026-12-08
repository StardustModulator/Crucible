// What a 3D stage shows until three.js is loaded and has drawn its first frame.
export function Loading3D() {
  return <div className="loading3d" role="status"><span className="spinner" aria-hidden /><span>Loading 3D</span></div>;
}
