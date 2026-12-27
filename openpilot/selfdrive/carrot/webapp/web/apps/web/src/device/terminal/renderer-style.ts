// xterm appends a node, sets its text on theme/size changes and calls remove
// when disposed. Keep that lifetime while using CSSOM under style-src 'self'.
export function rendererStyle() {
  const marker = document.createElement('template');
  const sheet = ownSheet() ?? sharedSheet();
  Object.defineProperty(marker, 'textContent', { set: sheet.write });
  marker.remove = () => {
    sheet.drop();
    marker.parentNode?.removeChild(marker);
  };
  return marker;
}

function ownSheet() {
  let sheet: CSSStyleSheet;
  try {
    sheet = new CSSStyleSheet();
  } catch {
    return; // Safari before 16.4
  }
  document.adoptedStyleSheets = [...document.adoptedStyleSheets, sheet];
  return {
    write: (css: string) => { sheet.replaceSync(css); },
    drop: () => { document.adoptedStyleSheets = document.adoptedStyleSheets.filter(item => item !== sheet); },
  };
}

/** One group rule at the end of a linked style sheet holds everything xterm writes. */
function sharedSheet() {
  const sheet = [...document.styleSheets].find(item => item.href?.startsWith(location.origin))!;
  let rule: CSSRule | undefined;
  const drop = () => {
    const index = [...sheet.cssRules].findIndex(item => item === rule);
    if (index >= 0) sheet.deleteRule(index);
    rule = undefined;
  };
  return {
    write: (css: string) => {
      drop();
      rule = sheet.cssRules[sheet.insertRule(`@media all {${css}}`, sheet.cssRules.length)];
    },
    drop,
  };
}
