import asyncio
import json
import os
import subprocess
import threading
import time
import types

import pytest
from aiohttp import web

from openpilot.selfdrive.carrot.server.features import c3_agnos

TOKEN = 'token'
OLD, NEW = '19.8-carrot-bt1', '20.8-carrot-bt1'
ON, OFF = {'action': 'on', 'confirmed': True}, {'action': 'off', 'confirmed': True}


@pytest.fixture
def c3(monkeypatch, tmp_path):
  """The real script, looking at a made-up C3 that is parked with openpilot running."""
  script = c3_agnos.trial.__wrapped__()
  monkeypatch.setattr(c3_agnos, 'trial', lambda: script)
  for name in ('TRIAL', 'LOG', 'LOCK', 'PACKAGES', 'MODEL', 'VERSION', 'PARAMS', 'PARKED', 'STAGING', 'PROC'):
    monkeypatch.setattr(script, name, tmp_path / name)
  monkeypatch.setattr(c3_agnos, 'validate_request', lambda request, mutate=False, jetson=False: False)
  monkeypatch.setattr(c3_agnos, 'OUTPUT', tmp_path / 'hlpilot/out')
  monkeypatch.setattr(c3_agnos.Job, 'failure', None)
  script.PARAMS.mkdir()
  started = []
  class Device:
    module = script
    calls = started
    def set(self, version=OLD, model='comma tici', onroad='0', updater='idle', allowed=True, heard=True, age=0, **trial):
      script.PARKED.write_text(json.dumps({'t': time.monotonic() - age, 'allowed': allowed, 'ignition_heard': heard}))
      script.MODEL.write_text(model + '\0')
      script.VERSION.write_text(version + '\n')
      (script.PARAMS / 'IsOnroad').write_text(onroad)
      (script.PARAMS / 'UpdaterState').write_text(updater)
      script.TRIAL.unlink(missing_ok=True)
      if trial:
        script.TRIAL.write_text(json.dumps(trial))
    def process(self, pid, *args, output=None):
      (script.PROC / f'{pid}/fd').mkdir(parents=True)
      (script.PROC / f'{pid}/cmdline').write_text('\0'.join(args) + '\0')
      (script.PROC / f'{pid}/fd/1').symlink_to(output or '/dev/pts/0')
    def runs(self, action, output=None):
      self.process(77, '/usr/local/venv/bin/python3', '/data/openpilot/scripts/c3_agnos20.py', action, output=output)
  monkeypatch.setattr(c3_agnos.Job, 'start', classmethod(lambda cls, action: started.append(action)))
  device = Device()
  device.process(1, './manager.py')
  device.set()
  return device


class Content:
  def __init__(self, body): self.body = body
  async def read(self, size): return self.body


def ask(body=None, csrf=TOKEN):
  data = json.dumps(body).encode()
  request = types.SimpleNamespace(app={c3_agnos.STATE_KEY: types.SimpleNamespace(csrf=TOKEN, jetson_csrf='other')}, headers={'X-HL-CSRF': csrf},
                                  content_type='application/json', content_length=len(data), content=Content(data))
  answer = asyncio.run(c3_agnos.get_status(request) if body is None else c3_agnos.act(request))
  return answer.status, json.loads(answer.body)


@pytest.mark.parametrize('model', ['comma tizi', 'comma mici', ''])
def test_other_devices_have_nothing_to_show_or_start(c3, model):
  c3.set(model=model)
  assert ask()[1] == {'ok': True, 'csrf': TOKEN, 'c3': False}
  assert ask(ON) == (409, {'ok': False, 'code': 'c3', 'error': 'c3'}) and c3.calls == []


@pytest.mark.parametrize(('version', 'trial', 'phase', 'offer'), [
  (OLD, {}, 'ready', 'on'),
  (OLD, {'phase': 'testing', 'boots': 0}, 'installed', 'off'),
  (NEW, {'phase': 'testing', 'boots': 2}, 'testing', 'off'),
  (NEW, {'boots': 2}, 'testing', 'off'),
  (NEW, {'phase': 'confirmed'}, 'confirmed', 'off'),
  (NEW, {'phase': 'returning'}, 'returning', None),
  (NEW, {}, 'leaving', None),
  ('18.2', {}, 'other', None),
])
def test_each_state_offers_what_the_script_would_do(c3, version, trial, phase, offer):
  c3.set(version, **trial)
  now = ask()[1]
  assert (now['phase'], now['offer'], now['blocked'], now['job']) == (phase, offer, '', None)
  assert now['version'] == version.split('-')[0] and now['starts'] == trial.get('boots', 0) and now['limit'] == 3
  for body in (ON, OFF):
    c3.calls.clear()
    status, answer = ask(body)
    assert (status, c3.calls) == ((200, [offer]) if body['action'] == offer else (409, []))
    assert answer.get('code', 'changed') == 'changed'


def test_an_update_that_waits_for_the_restart_comes_first(c3, monkeypatch):
  monkeypatch.setattr(c3.module, 'update_waits', lambda: True)
  assert ask()[1]['blocked'] == 'waits' and ask(ON)[1]['code'] == 'waits' and c3.calls == []
  c3.set(NEW, phase='confirmed')
  assert ask(OFF)[0] == 200   # going back does not wait for it


def test_an_unreadable_version_is_no_other_version(c3):
  c3.module.VERSION.unlink()
  assert (ask()[1]['phase'], ask()[1]['offer']) == ('unknown', None)


def test_an_unreadable_trial_offers_nothing(c3):
  c3.set(NEW, phase='confirmed')
  c3.module.TRIAL.chmod(0)
  try:
    assert ask()[1]['phase'] == 'unknown' and ask(OFF)[1]['code'] == 'changed' and c3.calls == []
  finally:
    c3.module.TRIAL.chmod(0o644)


@pytest.mark.parametrize(('state', 'code'), [({'onroad': '1'}, 'drive'), ({'onroad': ''}, 'drive'), ({'allowed': False}, 'drive'),
                                              ({'updater': 'downloading...'}, 'update')])
def test_nothing_starts_in_a_drive_or_during_an_update(c3, state, code):
  for version, trial, body in ((OLD, {}, ON), (NEW, {'phase': 'confirmed'}, OFF)):
    c3.set(version, **state, **trial)
    assert ask()[1]['blocked'] == code
    assert ask(body) == (409, {'ok': False, 'code': code, 'error': code}) and c3.calls == []


@pytest.mark.parametrize('state', [{'age': 9}, {'heard': False}])
def test_going_back_does_not_need_a_manager_or_a_panda_that_answers(c3, state):
  c3.set(**state)
  assert ask()[1]['blocked'] == 'drive' and ask(ON)[1]['code'] == 'drive'
  c3.set(NEW, phase='confirmed', **state)
  assert ask()[1]['blocked'] == '' and ask(OFF)[0] == 200


def test_nobody_restarts_a_car_whose_manager_ended_in_a_drive(c3):
  c3.set(NEW, phase='confirmed', allowed=False, age=600)
  (c3.module.PROC / '1/cmdline').unlink()
  assert ask()[1]['blocked'] == 'drive' and ask(OFF) == (409, {'ok': False, 'code': 'drive', 'error': 'drive'}) and c3.calls == []


@pytest.mark.parametrize(('args', 'action'), [(('c3_agnos20.py', 'on'), 'on'), (('scripts/c3_agnos20.py', 'off', '--now'), 'off'),
                                             (('scripts/c3_agnos20.py', 'watch'), None), (('nano', 'c3_agnos20.py'), None)])
def test_it_is_also_seen_when_it_runs_in_a_terminal(c3, args, action):
  c3.process(78, 'python3', *args)
  assert (ask()[1]['job'] or {}).get('action') == action


@pytest.mark.parametrize(('lines', 'stage', 'percent'), [
  ('', 'prepare', None),
  ('20.8을 받아 설치해요\nChecking xbl: 0\n', 'prepare', None),
  ('Downloading boot: 80\n', 'prepare', None),
  ('Checking system: 0\nDownloading system: 41\n', 'download', 41),
  ('Downloading system: 100\nInstalling system: 7\nsomething else\n', 'install', 7),
])
def test_progress_comes_from_what_the_script_wrote(c3, lines, stage, percent):
  c3_agnos.OUTPUT.parent.mkdir()
  c3_agnos.OUTPUT.write_text(lines)
  c3.runs('on', output=c3_agnos.OUTPUT)
  assert ask()[1]['job'] == {'action': 'on', 'stage': stage, 'percent': percent}
  assert ask(ON)[1]['code'] == 'running' and c3.calls == []


def test_one_started_over_ssh_counts_but_not_the_output_of_an_older_one(c3):
  c3_agnos.OUTPUT.parent.mkdir()
  c3_agnos.OUTPUT.write_text('Installing system: 99\n')
  c3.runs('on')
  assert ask()[1]['job'] == {'action': 'on', 'stage': 'prepare', 'percent': None}
  c3.set(OLD, phase='testing', boots=0)   # it is done and waits for the restart
  assert ask()[1]['job']['stage'] == 'reboot'


def test_taking_it_back_before_the_restart_restarts_nothing(c3):
  c3.set(OLD, phase='testing', boots=0)
  c3.runs('off')
  assert ask()[1]['job'] == {'action': 'off', 'stage': 'prepare', 'percent': None}


def test_the_checks_of_the_launcher_are_not_a_job(c3):
  c3.set(NEW, phase='testing', boots=1)
  c3.process(78, 'python3', '/data/openpilot/scripts/c3_agnos20.py', 'watch')
  assert ask()[1]['job'] is None


def test_records_and_the_reason_are_shown(c3):
  c3.set(NEW, phase='confirmed', reason='다른 슬롯이 19.8이 아니에요')
  c3.module.LOG.write_text(''.join(f'2026-12-27 10:0{n}:00 기록 {n}\n' for n in range(8)))
  now = ask()[1]
  assert now['reason'] == '다른 슬롯이 19.8이 아니에요' and now['records'] == [f'2026-12-27 10:0{n}:00 기록 {n}' for n in range(3, 8)]


@pytest.mark.parametrize('body', [{'action': 'on'}, {'action': 'on', 'confirmed': 1}, {'action': 'boot', 'confirmed': True}, {**ON, 'more': 1}, []])
def test_only_a_confirmed_on_or_off_is_taken(c3, body):
  with pytest.raises(web.HTTPBadRequest):
    ask(body)
  with pytest.raises(web.HTTPForbidden):
    ask(ON, csrf='wrong')
  assert c3.calls == []


def test_two_pages_start_it_once(c3, monkeypatch):
  def start(action):
    c3.calls.append(action)
    c3.runs(action)
  monkeypatch.setattr(c3_agnos.Job, 'start', start)
  answers = []
  threads = [threading.Thread(target=lambda: answers.append(c3_agnos.ask('on'))) for _ in range(4)]
  for thread in threads:
    thread.start()
  for thread in threads:
    thread.join()
  assert sorted(answers) == ['', 'running', 'running', 'running'] and c3.calls == ['on']


@pytest.fixture
def job(monkeypatch, tmp_path):
  """The real start, with a script of its own."""
  c3_agnos.trial()   # before SCRIPT is another one
  monkeypatch.setattr(c3_agnos, 'OUTPUT', tmp_path / 'new/out')
  monkeypatch.setattr(c3_agnos, 'ROOT', tmp_path)
  monkeypatch.setattr(c3_agnos.Job, 'failure', 'from before')
  def run(code):
    script = tmp_path / 'script.py'
    script.write_text(code)
    monkeypatch.setattr(c3_agnos, 'SCRIPT', script)
    return c3_agnos.Job.start('on')
  return run


def test_why_it_failed_is_kept(job):
  process = job('import sys\nprint("Installing system: 3")\nprint("설치하지 못했어요")\nprint()\nsys.exit(1)')
  assert c3_agnos.Job.failure is None
  assert process.wait(20) == 1
  end = time.monotonic() + 5
  while c3_agnos.Job.failure is None and time.monotonic() < end:
    time.sleep(.01)
  assert c3_agnos.Job.failure == '설치하지 못했어요'


def test_it_goes_on_without_this_server(job):
  process = job('import os, sys\nprint(os.getsid(0) == os.getpid(), sys.argv[1:], repr(sys.stdin.read()), flush=True)\nimport time; time.sleep(20)')
  try:
    end = time.monotonic() + 10
    while not c3_agnos.output_lines() and time.monotonic() < end:
      time.sleep(.01)
    assert c3_agnos.output_lines() == ["True ['on'] ''"] and process.poll() is None and os.getsid(process.pid) != os.getsid(0)
  finally:
    process.kill()


def test_report_is_what_the_script_says(c3, monkeypatch, tmp_path):
  script = tmp_path / 'script.py'
  monkeypatch.setattr(c3_agnos, 'SCRIPT', script)
  monkeypatch.setattr(c3_agnos, 'ROOT', tmp_path)
  script.write_text('import sys; print("기기: C3", sys.argv[1:])')
  answer = asyncio.run(c3_agnos.get_report(None))
  assert json.loads(answer.body) == {'ok': True, 'text': "기기: C3 ['status']"}
  script.write_text('raise SystemExit(3)')
  assert asyncio.run(c3_agnos.get_report(None)).status == 500
  c3.set(model='comma mici')
  with pytest.raises(web.HTTPNotFound):
    asyncio.run(c3_agnos.get_report(None))


def test_the_words_the_progress_is_read_by_are_those_of_the_installer():
  source = (c3_agnos.ROOT / 'openpilot/system/hardware/tici/agnos.py').read_text(encoding='utf-8')
  for words in c3_agnos.STAGES:
    assert f"report_progress(f\"{words.split()[0]} {{partition['name']}}\"" in source
  assert 'print(f"{stage}: {max(0, min(progress, 100))}", flush=True)' in source
  assert c3_agnos.SCRIPT.is_file() and subprocess.run(['git', 'check-ignore', '-q', 'scripts/__pycache__/x.pyc'], cwd=c3_agnos.ROOT).returncode == 0
