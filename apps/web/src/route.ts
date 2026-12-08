// The hash route. A real navigation (a link, back/forward, typing a URL) fires `hashchange`; the app
// can also rewrite the URL in place (`replaceRoute`, e.g. a finished practice run becomes #/learn),
// which tells the router without counting as a navigation, so the screen on show is kept.

/** The event `replaceRoute` sends (the browser sends none for history.replaceState). */
export const ROUTE_REPLACED = 'crucible:route-replaced';

/** The route as path parts: '#/practice/a.b/c' → ['practice', 'a.b', 'c']. */
export const parseRoute = (hash: string): string[] => hash.replace(/^#\/?/, '').split('/').filter(Boolean).map(decodeURIComponent);

/** Rewrite the URL in place (no history entry, no navigation) and keep the router's state in step. */
export function replaceRoute(hash: string) {
  if (location.hash === hash) return;
  history.replaceState(history.state, '', hash);
  dispatchEvent(new Event(ROUTE_REPLACED));
}
