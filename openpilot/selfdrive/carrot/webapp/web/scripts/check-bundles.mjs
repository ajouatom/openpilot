import { deviceApps, inspectOutput } from './outputs.mjs';

for (const app of [...deviceApps, 'gallery']) {
  for (const mode of app === 'gallery' ? ['demo'] : ['demo', 'device']) {
    console.log(app, mode, inspectOutput(app, mode).size, 'files checked');
  }
}
