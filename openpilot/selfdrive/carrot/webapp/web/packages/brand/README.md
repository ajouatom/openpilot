# @carrot/brand

화면 본문에는 `@carrot/brand/fonts.css`의 Pretendard Variable을 사용합니다.
배지 라벨에만 `@carrot/brand/badge-font.css`의 Luckiest Guy를 사용합니다.
각 글꼴의 [OFL](fonts/OFL.txt)과 [Apache License 2.0](fonts/LuckiestGuy-LICENSE.txt)을 함께 배포하세요.

앱 아이콘과 로고는 `@carrot/brand/assets/*`에서 가져옵니다.
편집 가능한 배지는 `@carrot/brand/assets/badge/carrot-badge-template.svg`를 인라인 SVG로 넣고
`@carrot/brand/badge`의 `setBadgeLabel`과 `fitBadgeLabels`를 사용합니다.
기본 라벨과 프리셋은 `@carrot/brand/brand.config.json`에 있습니다.

`build`와 `check`는 저장소에 포함된 배지와 가로 로고의 라벨, 글꼴과 라이선스를 검사합니다.
빌드 중에는 자산을 다시 생성하지 않습니다.
