import { createEffect, createSignal, createUniqueId, For, onCleanup, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import {
  ActionMenu, Badge, Button, Checkbox, Dialog, IconButton, IconInfo, IconStar, IconStarFilled,
  MediaControls, NumberField, ProgressBar, Radio, SearchField, SegmentedControl, SelectField,
  Skeleton, SkipLink, SlidingIndicator, Spinner, Switch, TabPanel, Tabs, Toast, Tooltip,
} from '@carrot/ui';
import * as ui from '@carrot/ui';
import { UI_COMPONENT_META } from '@carrot/ui/meta';

export { UI_COMPONENT_META, ui };

const views = [
  { label: '목록', value: 'list' },
  { label: '상세', value: 'detail' },
];
const options = ['고속도로', '도심', '국도', '주차장', '산길', '해안도로', '교외', '터널', '교차로']
  .map((label) => ({ label, value: label }));

export const examples = {
  SkipLink: {
    api: 'targetId, label, linkRef',
    render() {
      const id = createUniqueId();
      let link: HTMLAnchorElement | undefined;
      return <>
        <Button size="sm" onClick={() => link?.focus()}>건너뛰기 링크에 포커스</Button>
        <SkipLink label="예시 본문으로 건너뛰기" targetId={id} linkRef={el => { link = el; }} />
        <p id={id} tabindex="-1">예시 본문</p>
      </>;
    },
  },
  Button: {
    api: 'variant, size, disabled, pressed, onClick, children',
    render() {
      const [count, setCount] = createSignal(0);
      return <>
        <Button variant="primary" onClick={() => setCount((n) => n + 1)}>추가</Button>
        <Button disabled={count() === 0} onClick={() => setCount(0)}>초기화</Button>
        <output>{count()}개</output>
      </>;
    },
  },
  IconButton: {
    api: 'label, title, size, variant, disabled, pressed, aria-haspopup, onClick, children',
    render() {
      const [starred, setStarred] = createSignal(false);
      const [open, setOpen] = createSignal(false);
      return <>
        <IconButton label="즐겨찾기" pressed={starred()} onClick={() => setStarred(!starred())}>
          <Show when={starred()} fallback={<IconStar />}><IconStarFilled /></Show>
        </IconButton>
        <IconButton label="영상 위에 두는 버튼" variant="floating"><IconInfo /></IconButton>
        <IconButton label="설정 코드" aria-haspopup="dialog" onClick={() => setOpen(true)}><IconInfo /></IconButton>
        <Dialog title="설정 코드" closeLabel="닫기" open={open()} onClose={() => setOpen(false)}>
          설정 화면의 제목 옆에 있는 정보 버튼으로 현재 설정과 저장한 기준을 비교합니다.
        </Dialog>
        <output>{starred() ? '즐겨찾기에 추가됨' : '즐겨찾기 해제됨'}</output>
      </>;
    },
  },
  Switch: {
    api: 'label, checked, disabled, onChange',
    render() {
      const [enabled, setEnabled] = createSignal(true);
      return <>알림 <Switch checked={enabled()} onChange={setEnabled} label="알림" /></>;
    },
  },
  Checkbox: {
    api: 'label, description, checked, indeterminate, disabled, onChange',
    render() {
      const [items, setItems] = createSignal([true, false]);
      const all = () => items().every(Boolean);
      return <div class="live-row">
        <Checkbox checked={all()} indeterminate={!all() && items().some(Boolean)}
          onChange={(checked) => setItems(items().map(() => checked))} label="전체 선택" />
        {items().map((_, index) => (
          <Checkbox checked={items()[index]} label={String(index + 1)}
            onChange={(checked) => setItems(items().map((value, i) => i === index ? checked : value))} />
        ))}
      </div>;
    },
  },
  Radio: {
    api: 'name, value, label, checked, disabled, onChange',
    render() {
      const [view, setView] = createSignal('list');
      return <div class="live-row" role="radiogroup" aria-label="보기 방식">
        <For each={views}>{(v) => <Radio name="demo-view" label={v.label} value={v.value}
          checked={view() === v.value} onChange={setView} />}</For>
      </div>;
    },
  },
  SegmentedControl: {
    api: 'options, value, ariaLabel, size, appearance, disabled, onChange',
    render() {
      const [view, setView] = createSignal('list');
      const [period, setPeriod] = createSignal('day');
      return <>
        <SegmentedControl options={views} value={view()} onChange={setView} ariaLabel="보기 방식" />
        <SegmentedControl size="sm" appearance="inset" ariaLabel="기간"
          options={[{ value: 'day', label: '오늘' }, { value: 'week', label: '이번 주' }]}
          value={period()} onChange={setPeriod} />
      </>;
    },
  },
  NumberField: {
    api: 'value, min, max, step, unit, label, decreaseLabel, increaseLabel, cancelLabel, applyLabel, closeLabel, invalidLabel, onChange',
    render() {
      const [level, setLevel] = createSignal(50);
      return <NumberField label="밝기" value={level()} min={0} max={100} step={5} unit="%"
        onChange={setLevel} decreaseLabel="밝기 낮추기" increaseLabel="밝기 높이기"
        cancelLabel="취소" applyLabel="적용" closeLabel="닫기" invalidLabel="숫자를 입력하세요." />;
    },
  },
  SearchField: {
    api: 'value, placeholder, ariaLabel, clearLabel, onInput, inputRef',
    render() {
      const [query, setQuery] = createSignal('');
      return <div class="live-stack">
        <SearchField ariaLabel="도로 검색" placeholder="도로 검색" value={query()} onInput={setQuery} clearLabel="검색어 지우기" />
        <output>{options.filter((o) => o.label.includes(query().trim())).map((o) => o.label).join(', ') || '검색 결과가 없습니다.'}</output>
      </div>;
    },
  },
  SelectField: {
    api: 'options, value, label, triggerLabel, disabled, onChange',
    render() {
      const languages = ['한국어', 'English', '简体中文'].map(label => ({ value: label, label }));
      const [defaultLanguage, setDefaultLanguage] = createSignal(languages[0].value);
      const [follow, setFollow] = createSignal('');
      return <div class="live-stack">
        <span>웹 기본 언어</span>
        <SelectField options={languages} value={defaultLanguage()} onChange={setDefaultLanguage} label="웹 기본 언어" />
        <span>이 브라우저의 언어</span>
        <SelectField options={[{ value: '', label: '웹 기본값 따르기' }, ...languages]}
          value={follow()} onChange={setFollow} label="이 브라우저의 언어" />
        <output>표시 언어 · {follow() || defaultLanguage()}</output>
      </div>;
    },
  },
  Tooltip: {
    api: 'label, text, class, children',
    render: () => <Tooltip label="a1b2c3d4e 날짜" text="2026년 1월 1일">a1b2c3d4e</Tooltip>,
  },
  ActionMenu: {
    api: 'label, menuLabel, items, class, triggerClass, triggerText',
    render() {
      const [reversed, setReversed] = createSignal(false);
      const [time, setTime] = createSignal(false);
      const routes = () => time() ? ['도심 09:00', '국도 10:00'] : ['도심', '국도'];
      return <>
        <output>{(reversed() ? routes().reverse() : routes()).join(', ')}</output>
        <ActionMenu label="표시" menuLabel="기록 표시" triggerText="표시" items={[
          { label: '촬영 시각 표시', checked: time(), onSelect: () => setTime(!time()) },
          { label: '변경된 표시 초기화', disabled: !time(), onSelect: () => setTime(false) },
        ]} />
        <ActionMenu label="기록 더보기" menuLabel="기록 목록 작업" items={[
          { label: '순서 뒤집기', onSelect: () => setReversed(!reversed()) },
          { label: '촬영 시각 표시', checked: time(), onSelect: () => setTime(!time()) },
          { label: '기본 보기로 복원', separatorBefore: true, onSelect: () => {
            setReversed(false);
            setTime(false);
          } },
        ]} />
      </>;
    },
  },
  Dialog: {
    api: 'open, onClose, title, closeLabel, describedBy, backBehavior, children, footer, wide',
    render() {
      const [open, setOpen] = createSignal(false);
      const [road, setRoad] = createSignal(options[0].value);
      const hint = createUniqueId();
      return <>
        <Button aria-haspopup="dialog" onClick={() => setOpen(true)}>대화상자 열기</Button>
        <Dialog open={open()} onClose={() => setOpen(false)} title="대화상자 예시" closeLabel="닫기" describedBy={hint}
          footer={<Button variant="primary" onClick={() => setOpen(false)}>확인</Button>}>
          <p id={hint}>목록을 열고 Esc를 한 번씩 눌러 보세요. 목록이 먼저 닫히고 다음에 창이 닫힙니다.</p>
          <SelectField options={options} value={road()} onChange={setRoad} label="도로 선택" />
        </Dialog>
      </>;
    },
  },
  Badge: {
    api: 'tone, children',
    render() {
      const [saved, setSaved] = createSignal(false);
      return <>
        <Badge tone={saved() ? 'success' : 'neutral'}>{saved() ? '저장됨' : '초안'}</Badge>
        <Button onClick={() => setSaved(!saved())}>{saved() ? '편집' : '저장'}</Button>
      </>;
    },
  },
  Skeleton: {
    api: 'shape, class',
    render() {
      const [busy, setBusy] = createSignal(true);
      return <>
        <div class="live-stack">
          <span role="status">{busy() ? '설정을 불러오는 중…' : '설정을 불러왔습니다.'}</span>
          <div aria-busy={busy() ? 'true' : 'false'}>
            <Show when={busy()} fallback={<strong>즐겨찾기</strong>}>
              <Skeleton shape="text" />
            </Show>
          </div>
        </div>
        <Button onClick={() => setBusy(!busy())}>{busy() ? '완료' : '다시 시작'}</Button>
      </>;
    },
  },
  Spinner: {
    api: 'size, class',
    render() {
      const [busy, setBusy] = createSignal(true);
      return <>
        <span role="status" class="live-row">
          <Show when={busy()} fallback="완료"><Spinner /> 불러오는 중</Show>
        </span>
        <Button onClick={() => setBusy(!busy())}>{busy() ? '완료' : '다시 시작'}</Button>
      </>;
    },
  },
  Toast: {
    api: 'message, class',
    render() {
      const [message, setMessage] = createSignal('');
      let timer: number | undefined;
      onCleanup(() => window.clearTimeout(timer));
      return <>
        <Button onClick={() => {
          window.clearTimeout(timer);
          setMessage('예시를 저장했습니다.');
          timer = window.setTimeout(() => setMessage(''), 5000);
        }}>저장 알림 보기</Button>
        <Toast message={message()} />
      </>;
    },
  },
  Tabs: {
    api: 'items, value, ariaLabel, idPrefix, onChange, TabPanels, TabPanel',
    render() {
      const [active, setActive] = createSignal('list');
      return <div class="live-stack">
        <Tabs idPrefix="demo" ariaLabel="기록" items={views} value={active()} onChange={setActive} />
        <TabPanel idPrefix="demo" value="list" active={active() === 'list'}>최근 기록 목록입니다.</TabPanel>
        <TabPanel idPrefix="demo" value="detail" active={active() === 'detail'}>선택한 기록의 상세 정보입니다.</TabPanel>
      </div>;
    },
  },
  MediaControls: {
    api: 'playing, currentTime, duration, valueText, onTogglePlay, onSeek, onSeekingChange',
    render() {
      const duration = 90;
      const [position, setPosition] = createSignal(0);
      const [playing, setPlaying] = createSignal(false);
      const [seeking, setSeeking] = createSignal(false);

      const seek = (seconds: number) => {
        setPosition(seconds);
        if (seconds >= duration) setPlaying(false);
      };
      const toggle = () => {
        if (position() >= duration) setPosition(0);
        setPlaying(!playing());
      };
      createEffect(
        () => playing() && !seeking(),
        (running) => {
          if (!running) return;
          const timer = window.setInterval(() => seek(position() + 1), 1000);
          onCleanup(() => window.clearInterval(timer));
        },
      );

      return <div class="live-stack">
        <span>영상 없이 재생 시간을 조절해 보세요.</span>
        <MediaControls
          label="재생 예시" playLabel="재생" pauseLabel="일시정지" seekLabel="재생 위치"
          valueText={`전체 ${duration}초 중 ${position()}초`}
          playing={playing()} currentTime={position()} duration={duration}
          onTogglePlay={toggle} onSeek={seek} onSeekingChange={setSeeking}
        />
      </div>;
    },
  },
  ProgressBar: {
    api: 'value, max, ariaLabel',
    render() {
      const [percent, setPercent] = createSignal(25);
      return <div class="live-stack">
        <ProgressBar value={percent()} ariaLabel="작업 진행률" />
        <div class="live-row">
          <Button onClick={() => setPercent((percent() + 25) % 125)}>{percent() === 100 ? '초기화' : '다음 단계'}</Button>
          <output>{percent()}%</output>
          <Badge tone={percent() === 100 ? 'warning' : 'accent'}>
            {percent() === 100 ? '일부 실패 · 성공 3건, 실패 1건' : '진행 중'}
          </Badge>
        </div>
      </div>;
    },
  },
  SlidingIndicator: {
    api: 'track, selector, class',
    render() {
      const [view, setView] = createSignal('list');
      return <div class="live-track" role="group" aria-label="활성 표시기">
        <SlidingIndicator class="cw-indicator--segmented" track={view()} />
        <For each={views}>{(v) => <button type="button" aria-pressed={view() === v.value ? 'true' : 'false'}
          onClick={() => setView(v.value)}>{v.label}</button>}</For>
      </div>;
    },
  },
} satisfies Record<(typeof UI_COMPONENT_META)[number]['name'], {api: string; render: () => JSX.Element}>;
