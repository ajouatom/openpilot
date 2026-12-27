import '../../app/bootstrap';
import { render } from '@solidjs/web';
import { RecoveryPage } from './RecoveryPage';

const root = document.getElementById('root');
if (!root) throw new Error('Missing root');
render(() => <RecoveryPage />, root);
