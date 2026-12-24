import { createEffect, createSignal } from 'solid-js';
import { useNavigate, useSearchParams } from '@solidjs/router';
import { Toast } from '@carrot/ui';
import { driveStatus, startDemo, stopVision } from '@/entities/drive-state';
import { clearRecordingFailure, recordingFailure, recordingPending } from '@/entities/screen-recording';
import { createToast } from '@/shared/lib/toast';
import { DestinationDialog } from '@/features/select-destination';
import { DriveLayoutDialog } from '@/features/configure-drive-layout';
import { DriveWorkspace } from '@/widgets/drive-workspace';
import type { DriveOrientation } from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import './drive-page.css';

export function DrivePage() {
  const toast = createToast();
  createEffect(
    () => ({ failure: recordingFailure(), pending: recordingPending() }),
    ({ failure, pending }) => {
      if (pending) toast.clear();
      if (failure) {
        toast.show(t(failure === 'start' ? 'driveRecordStartFailed' : 'driveRecordStopFailed'));
        clearRecordingFailure();
      }
    },
  );
  const [query, setQuery] = useSearchParams();
  const navigate = useNavigate();
  const openDestination = (billing = false) => {
    setQuery({ panel: billing ? 'billing' : 'destination' }, { state: { fromDrive: true }, scroll: false });
  };
  const closeDestination = () => {
    if (window.history.state?.fromDrive) navigate(-1);
    else setQuery({ panel: null }, { replace: true, scroll: false });
  };
  createEffect(
    () => query.demo === '1' && driveStatus() === 'ready',
    (requested) => { if (requested) startDemo(); },
  );
  const closeDemo = () => {
    stopVision();
    if (query.demo === '1') setQuery({ demo: null }, { replace: true, scroll: false });
  };
  const [openedFromDock, setOpenedFromDock] = createSignal(false);
  const closeLayout = () => {
    setOpenedFromDock(false);
    if (query.panel === 'layout') setQuery({ panel: null }, { replace: true, scroll: false });
  };

  const [activeOrientation, setActiveOrientation] = createSignal<DriveOrientation>('horizontal');

  return (
    <div class="drive-page">
      <h1 class="drive-page__heading">{t('navDrive')}</h1>
      <DriveWorkspace onStopDemo={closeDemo} onOrientationChange={setActiveOrientation}
        onOpenLayout={() => setOpenedFromDock(true)} onOpenDestination={openDestination} />
      <DestinationDialog open={query.panel === 'destination' || query.panel === 'billing'}
        billing={query.panel === 'billing'} onClose={closeDestination} />
      <Toast message={toast.message()} />
      <DriveLayoutDialog
        open={openedFromDock() || query.panel === 'layout'}
        activeOrientation={activeOrientation()}
        onClose={closeLayout}
      />
    </div>
  );
}
