import { startIntro } from '@carrot/device-entry';
import '@carrot/brand/badge-font.css';
import '@/app/app.css';
import '@/pages/intro/intro.css';
import { canReadIntro } from '@carrot/device-entry/intro';
import { isPreview } from './flow';
import { Setup } from './Setup';

startIntro({ Page: Setup, enabled: caps => isPreview() || canReadIntro(caps) });
