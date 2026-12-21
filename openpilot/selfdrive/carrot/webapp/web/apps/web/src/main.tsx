import './app/bootstrap';
import { render } from '@solidjs/web';
import { Router } from './app/router';

const root = document.getElementById('root');
if (!root) throw new Error('Root element #root is missing');

render(() => <Router>{(props) => props.children}</Router>, root);
