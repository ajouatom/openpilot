import { createRouter, defineRoutes, hashHistory } from '@solidjs/router';
import StartGate from '@/app/StartGate';
import IntroLayout from '@/pages/intro/IntroLayout';
import WelcomeStep from '@/pages/intro/steps/WelcomeStep';
import RestoreStep from '@/pages/intro/steps/RestoreStep';
import CarStep from '@/pages/intro/steps/CarStep';
import HdaStep from '@/pages/intro/steps/HdaStep';
import ControlStep from '@/pages/intro/steps/ControlStep';
import LegalStep from '@/pages/intro/steps/LegalStep';
import ReviewStep from '@/pages/intro/steps/ReviewStep';
import DrivePlaceholder from '@/pages/drive-placeholder/DrivePlaceholder';

/**
 * Hash history keeps the playground build portable on any static path
 * (/apps/intro/dist/). The production app switches to browser history with
 * server-side fallback for /intro and /drive.
 */
const routes = defineRoutes([
  { path: '/', component: StartGate },
  {
    path: '/intro',
    component: IntroLayout,
    children: [
      { path: '/', component: WelcomeStep },
      { path: 'restore', component: RestoreStep },
      { path: 'car', component: CarStep },
      { path: 'hda', component: HdaStep },
      { path: 'control', component: ControlStep },
      { path: 'legal', component: LegalStep },
      { path: 'review', component: ReviewStep },
    ],
  },
  { path: '/drive', component: DrivePlaceholder },
  { path: '*', component: StartGate },
]);

export const Router = createRouter({ routes, history: hashHistory() });
