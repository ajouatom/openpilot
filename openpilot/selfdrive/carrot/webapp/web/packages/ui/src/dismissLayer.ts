type LayerObserver = (dismiss: () => void) => () => void;
const observers = new Set<LayerObserver>();

/** Hosts can supply Back handling without coupling UI controls to a router. */
export function observeDismissLayers(observer: LayerObserver) {
  observers.add(observer);
  return () => observers.delete(observer);
}

export function registerDismissLayer(dismiss: () => void) {
  const cleanups = Array.from(observers, observe => observe(dismiss));
  return () => cleanups.forEach(cleanup => cleanup());
}
