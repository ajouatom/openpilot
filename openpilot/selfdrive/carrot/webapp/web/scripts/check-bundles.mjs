import { readFileSync } from 'node:fs';
import { deviceApps, inspectOutput, inspectText } from './outputs.mjs';

for (const app of [...deviceApps, 'gallery']) {
  for (const mode of app === 'gallery' ? ['demo'] : ['demo', 'device']) {
    console.log(app, mode, inspectOutput(app, mode).size, 'files checked');
  }
}
const handoff = readFileSync(new URL('../apps/web/dist-handoff/index.html', import.meta.url), 'utf8');
inspectText('handoff', 'handoff.html', handoff);
