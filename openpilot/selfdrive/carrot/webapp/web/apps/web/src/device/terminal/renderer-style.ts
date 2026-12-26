// xterm appends a node, sets its text on theme/size changes and calls remove
// when disposed. Keep that lifetime while using CSSOM under style-src 'self'.
export function rendererStyle() {
  const marker = document.createElement('template');
  const sheet = new CSSStyleSheet();
  document.adoptedStyleSheets = [...document.adoptedStyleSheets, sheet];
  Object.defineProperty(marker, 'textContent', {
    set(css: string) { sheet.replaceSync(css); },
  });
  marker.remove = () => {
    document.adoptedStyleSheets = document.adoptedStyleSheets.filter(item => item !== sheet);
    marker.parentNode?.removeChild(marker);
  };
  return marker;
}
