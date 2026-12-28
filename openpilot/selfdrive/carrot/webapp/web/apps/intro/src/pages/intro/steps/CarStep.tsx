import { For, Show, createMemo, createSignal, onSettled } from 'solid-js';
import { Button, SearchField, Spinner } from '@carrot/ui';
import { useLocation, useNavigate } from '@solidjs/router';
import type { CarCatalog, CarModel } from '@/entities/car-catalog';
import { isHkgMaker } from '@/entities/car-catalog';
import { formatNumber, t } from '@/shared/i18n';
import {
  BackButton,
  ErrorBanner,
  ListRow,
  car,
  hda,
  introApi,
  selectCar,
} from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

type CarView = 'search' | 'models' | 'makers';

export default function CarStep() {
  const navigate = useNavigate();
  const location = useLocation();

  const [choice, setChoice] = createSignal(car());
  const [catalog, setCatalog] = createSignal<CarCatalog | null>(null);
  const [loading, setLoading] = createSignal(true);
  const [loadFailed, setLoadFailed] = createSignal(false);
  const [query, setQuery] = createSignal('');

  let heading: HTMLHeadingElement;
  const loadCatalog = () => {
    // The retry button unmounts while the list loads. Keep the next Tab on search.
    if (loadFailed()) heading.focus();
    setLoading(true);
    setLoadFailed(false);
    introApi
      .loadCars()
      .then((result) => {
        setCatalog(result);
        setLoading(false);
      })
      .catch(() => {
        setLoadFailed(true);
        setLoading(false);
      });
  };

  onSettled(() => {
    loadCatalog();
  });

  const makerParam = () => {
    const raw = location.query.maker;
    if (Array.isArray(raw)) return raw[0] ?? '';
    return typeof raw === 'string' ? raw : '';
  };

  const headingRef = useHeadingFocus(makerParam);
  const editing = () => location.query.edit === '1';

  const makerRows = createMemo(() => {
    const data = catalog();
    if (!data) return [] as { name: string; count: number }[];
    return Object.entries(data.makers).map(([name, models]) => ({ name, count: models.length }));
  });

  const activeMaker = createMemo(() => {
    const param = makerParam();
    const data = catalog();
    return param && data && Object.hasOwn(data.makers, param) ? param : '';
  });

  const models = createMemo<readonly CarModel[]>(() => {
    const maker = activeMaker();
    const data = catalog();
    return maker && data ? data.makers[maker] ?? [] : [];
  });

  const normalizedQuery = createMemo(() => query().trim().toLowerCase());

  const searchResults = createMemo<readonly CarModel[]>(() => {
    const needle = normalizedQuery();
    const data = catalog();
    if (!needle || !data) return [];
    const out: CarModel[] = [];
    for (const { name: maker } of makerRows()) {
      const makerMatches = maker.toLowerCase().includes(needle);
      for (const model of data.makers[maker] ?? []) {
        if (
          makerMatches ||
          model.name.toLowerCase().includes(needle) ||
          model.fullName.toLowerCase().includes(needle)
        ) {
          out.push(model);
        }
      }
    }
    return out;
  });

  const view = createMemo<CarView>(() => {
    if (normalizedQuery()) return 'search';
    if (activeMaker()) return 'models';
    return 'makers';
  });

  const chooseMaker = (maker: string) => {
    const edit = editing() ? '&edit=1' : '';
    navigate(`/intro/car?maker=${encodeURIComponent(maker)}${edit}`);
  };

  const visibleChoice = createMemo(() => {
    const model = choice();
    if (!model || loading() || loadFailed()) return null;
    if (view() === 'search') return searchResults().includes(model) ? model : null;
    return activeMaker() && activeMaker() !== model.maker ? null : model;
  });

  const goNext = () => {
    const model = visibleChoice();
    if (!model) return;
    selectCar(model);
    if (editing()) {
      const needsHda = isHkgMaker(model.maker) && hda() === null;
      navigate(needsHda ? '/intro/hda?edit=1' : '/intro/review');
      return;
    }
    navigate(isHkgMaker(model.maker) ? '/intro/hda' : '/intro/control');
  };

  const goBack = () => {
    if (view() === 'models') navigate(editing() ? '/intro/car?edit=1' : '/intro/car');
    else navigate(editing() ? '/intro/review' : '/intro');
  };

  return (
    <section class="intro-step intro-car">
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={(element) => { heading = element; headingRef(element); }}>
          {view() === 'models' ? activeMaker() : t('car.title')}
        </h1>
        <p class="intro-lead">
          {view() === 'models' ? t('car.chooseModelLead') : t('car.lead')}
        </p>
      </header>

      <SearchField
        value={query()}
        class="intro-search"
        ariaLabel={t('car.searchLabel')}
        clearLabel={t('car.clearSearch')}
        placeholder={t('car.searchLabel')}
        onInput={setQuery}
      />

      <div class="intro-car__results">
        <Show
          when={!loading()}
          fallback={
            <p class="intro-status" role="status">
              <Spinner size="sm" />
              {t('car.loading')}
            </p>
          }
        >
          <Show
            when={!loadFailed()}
            fallback={
              <div class="intro-load-error">
                <ErrorBanner message={t('car.loadFailed')} />
                <Button variant="secondary" onClick={loadCatalog}>
                  {t('car.retry')}
                </Button>
              </div>
            }
          >
            <Show when={view() === 'search'}>
              <Show
                when={searchResults().length > 0}
                fallback={<p class="intro-empty">{t('car.noResults')}</p>}
              >
                <ul class="intro-list">
                  <For each={searchResults()}>
                    {(model) => (
                      <li class="intro-list__item">
                        <ListRow
                          title={model.name}
                          meta={model.maker}
                          active={choice()?.fullName === model.fullName}
                          pressed={choice()?.fullName === model.fullName}
                          onSelect={() => setChoice(model)}
                        />
                      </li>
                    )}
                  </For>
                </ul>
              </Show>
              <p class="sr-only" role="status" aria-live="polite">
                {searchResults().length > 0
                  ? t('car.resultsStatus', { n: formatNumber(searchResults().length) })
                  : t('car.noResults')}
              </p>
            </Show>

            <Show when={view() === 'models'}>
              <ul class="intro-list">
                <For each={models()}>
                  {(model) => (
                    <li class="intro-list__item">
                      <ListRow
                        title={model.name}
                        active={choice()?.fullName === model.fullName}
                        pressed={choice()?.fullName === model.fullName}
                        onSelect={() => setChoice(model)}
                      />
                    </li>
                  )}
                </For>
              </ul>
            </Show>

            <Show when={view() === 'makers'}>
              <ul class="intro-list">
                <For each={makerRows()}>
                  {(maker) => (
                    <li class="intro-list__item">
                      <ListRow
                        title={maker.name}
                        meta={t('car.modelCount', { n: formatNumber(maker.count) })}
                        active={choice()?.maker === maker.name}
                        onSelect={() => chooseMaker(maker.name)}
                      />
                    </li>
                  )}
                </For>
              </ul>
            </Show>
          </Show>
        </Show>
      </div>

      <div class="intro-actions intro-actions--split">
        <BackButton
          label={view() === 'models' ? t('car.allMakers') : undefined}
          onClick={goBack}
        />
        <Button variant="primary" disabled={!visibleChoice()} onClick={goNext}>
          {t('common.next')}
        </Button>
      </div>
    </section>
  );
}
