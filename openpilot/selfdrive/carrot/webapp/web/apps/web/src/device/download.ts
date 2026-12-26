// Start the download in the current user action. The browser owns completion.
export function downloadText(filename: string, text: string, type: 'text/plain' | 'application/json') {
  const link = document.createElement('a');
  const url = URL.createObjectURL(new Blob([text], { type: type + ';charset=utf-8' }));
  try {
    link.href = url;
    link.download = filename;
    document.body.append(link);
    link.click();
  } finally {
    link.remove();
    window.setTimeout(URL.revokeObjectURL, 1000, url);
  }
}
