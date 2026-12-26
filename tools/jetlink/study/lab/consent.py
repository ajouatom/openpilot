"""Explicit off-road enrolment, separate from ordinary summary research."""
import argparse
from openpilot.common import big_model_catalog as catalog


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('action', choices=('enable', 'disable', 'status'))
  action = parser.parse_args().action
  path = catalog.storage() / 'shadow-lab-v1'
  if action == 'disable':
    path.unlink(missing_ok=True)
  elif action == 'enable':
    from openpilot.common.params import Params
    if not Params().get_bool('IsOffroad') or not catalog.study_requested():
      parser.error('Park, switch ignition off and enable eligible steering research first.')
    print('광각과 실내 창문 주변 영상은 USB로 전송 후 메모리에서 처리합니다. 동승자 동의를 확인하세요.')
    print('전방 영상 특징, 주행 정보와 모델 예측을 기기에 저장합니다. 자동 업로드와 차량 제어는 없습니다.')
    print('Wide and cabin window images are processed in RAM over USB. Obtain passenger consent.')
    print('Front features, driving data and predictions are stored locally. No uploads or control.')
    if input('Type AGREE to opt in: ').strip() != 'AGREE' or not Params().get_bool('IsOffroad'):
      parser.error('Not enabled')
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open('xb') as f:
      f.write(b'windows+local-features-v1')
  print('Consent:', catalog.lab_consent(), 'Restart both devices after changes.')


if __name__ == '__main__':
  main()
