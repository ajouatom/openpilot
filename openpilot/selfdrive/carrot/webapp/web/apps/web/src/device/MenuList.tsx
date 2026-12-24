import { LinkList } from './LinkList';
import type { Menu } from './menus';

type Translate = (key: Menu['labelKey']) => string;

export function MenuList(props: { entries: readonly Menu[]; t: Translate }) {
  return <LinkList entries={props.entries.map(m => ({ href: m.href, title: props.t(m.labelKey) }))} />;
}
