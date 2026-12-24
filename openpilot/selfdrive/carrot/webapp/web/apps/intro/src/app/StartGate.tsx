import { onSettled } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { introApi } from '@/features/intro';

/** "/" sends a completed device to the landing placeholder and everyone else to the intro. */
export default function StartGate() {
  const navigate = useNavigate();
  const location = useLocation();

  onSettled(() => {
    const wantsPreview = location.query.preview === '1';
    if (!wantsPreview && introApi.isDemoCompleted()) {
      navigate('/drive', { replace: true });
      return;
    }
    navigate(wantsPreview ? '/intro?preview=1' : '/intro', { replace: true });
  });

  return <div class="boot-screen" aria-hidden="true" />;
}
