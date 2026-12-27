"""Tools > AGNOS 20.8 trial, on a comma three (C3) only. scripts/c3_agnos20.py does the work; this starts it and says how it goes."""
import asyncio
from functools import cache
import hmac
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import threading

from aiohttp import web

from .remote_support import STATE_KEY, response, validate_request

ROOT = Path(__file__).resolve().parents[5]
SCRIPT = ROOT / 'scripts/c3_agnos20.py'
OUTPUT = Path('/data/hlpilot/agnos20-c3.out')
REPORT_S = 60
RECORDS = 5
STAGES = {'Downloading system': 'download', 'Installing system': 'install'}   # the others are over in a moment
OFFERS = {'ready': 'on', 'installed': 'off', 'testing': 'off', 'confirmed': 'off'}


@cache
def trial():
  """The script as a module. Not at the top: a problem in it must not keep the web settings from starting."""
  spec = importlib.util.spec_from_file_location('c3_agnos20', SCRIPT)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


class Job:
  """The last one started from here. The script goes on without this server, so what runs now is read from the processes."""
  failure = None
  lock = threading.Lock()

  @classmethod
  def start(cls, action):
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT.open('wb') as output:
      process = subprocess.Popen([sys.executable, str(SCRIPT), action], cwd=ROOT, env={**os.environ, 'PYTHONUTF8': '1'},
                                 stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    cls.failure = None
    threading.Thread(target=cls.finish, args=(process,), name='c3-agnos', daemon=True).start()
    return process

  @classmethod
  def finish(cls, process):
    if process.wait() != 0:
      cls.failure = next(reversed(output_lines()), '') or str(process.returncode)


def output_lines():
  return [line for line in trial().read(OUTPUT)[-4000:].splitlines() if line.strip()]


def running():
  """(what the script does now, or None, and whether it writes to OUTPUT). It may have been started over SSH."""
  t = trial()
  for path in t.PROC.glob('[0-9]*/cmdline'):
    args = t.read(path).split('\0')
    action = next((after for arg, after in zip(args, args[1:], strict=False) if Path(arg).name == SCRIPT.name), None)
    if action in ('on', 'off'):
      try:
        return action, os.readlink(path.parent / 'fd/1') == str(OUTPUT)
      except OSError:
        return action, False
  return None, False


def progress():
  for line in reversed(output_lines()):
    if match := re.fullmatch(r'(.+): (\d{1,3})', line):
      stage = STAGES.get(match[1], 'prepare')
      return stage, int(match[2]) if stage != 'prepare' else None
  return 'prepare', None


def status():
  t = trial()
  if not t.is_c3():
    return {'c3': False}
  version = t.read(t.VERSION)
  action, ours = running()
  record = {}
  try:
    kept = t.TRIAL.exists()
    record = t.load_trial() if kept else {}
    if not version:
      phase = 'unknown'
    elif version == t.NEW_VERSION:
      phase = 'leaving' if not kept else record.get('phase') or 'testing'
    elif version == t.OLD_VERSION:
      phase = 'installed' if kept else 'ready'
    else:
      phase = 'other'
  except OSError:
    phase = 'unknown'
  offer, blocked = OFFERS.get(phase), ''
  if offer and not action:
    try:
      blocked = 'drive'
      t.require_parked(back=offer == 'off')
      blocked = 'update'
      t.require_no_update()
      blocked = 'waits' if offer == 'on' and t.update_waits() else ''
    except (t.TrialError, OSError):
      pass
  job = None
  if action:
    ends = phase in ('returning', 'leaving') or (phase == 'installed' and action == 'on')   # off then only takes it back
    stage, percent = ('reboot', None) if ends else progress() if ours else ('prepare', None)
    job = {'action': action, 'stage': stage, 'percent': percent}
  return {'c3': True, 'version': version.split('-')[0], 'phase': phase, 'starts': record.get('boots', 0), 'limit': t.MAX_UNCONFIRMED_BOOTS,
          'reason': record.get('reason', ''), 'offer': offer, 'blocked': blocked, 'job': job, 'failure': None if action else Job.failure,
          'records': [line for line in t.read(t.LOG).splitlines() if line][-RECORDS:]}


async def get_status(request):
  tailnet = validate_request(request, jetson=True)
  state = request.app[STATE_KEY]
  return response({'ok': True, 'csrf': state.jetson_csrf if tailnet else state.csrf, **await asyncio.to_thread(status)})


async def get_report(request):
  """What a tester sends."""
  validate_request(request, jetson=True)
  if not await asyncio.to_thread(trial().is_c3):
    raise web.HTTPNotFound()
  try:
    result = await asyncio.to_thread(subprocess.run, [sys.executable, str(SCRIPT), 'status'], cwd=ROOT, env={**os.environ, 'PYTHONUTF8': '1'},
                                     stdin=subprocess.DEVNULL, capture_output=True, timeout=REPORT_S, check=True)
  except (OSError, subprocess.SubprocessError):
    return response({'ok': False, 'code': 'report'}, 500)
  return response({'ok': True, 'text': result.stdout.decode('utf-8', 'replace').strip()})


def ask(action):
  """'' once the script runs, or why not."""
  with Job.lock:   # two pages
    now = status()   # not what the page saw
    if not now['c3']:
      return 'c3'
    if now['job']:
      return 'running'
    if action != now['offer']:
      return 'changed'
    if now['blocked']:
      return now['blocked']
    try:
      Job.start(action)
    except OSError:
      return 'start'
    return ''


async def act(request):
  tailnet = validate_request(request, mutate=True, jetson=True)
  state = request.app[STATE_KEY]
  if not hmac.compare_digest(request.headers.get('X-HL-CSRF', ''), state.jetson_csrf if tailnet else state.csrf):
    raise web.HTTPForbidden(text='Refresh this page before continuing.')
  if request.content_type != 'application/json' or (request.content_length or 0) > 1024:
    raise web.HTTPBadRequest(text='Expected a small JSON request.')
  try:
    body = json.loads(await request.content.read(1025))
    if set(body) != {'action', 'confirmed'} or body['action'] not in ('on', 'off') or body['confirmed'] is not True:
      raise ValueError('Explicit confirmation is required')
  except (ValueError, TypeError):
    raise web.HTTPBadRequest(text='Invalid operation.') from None
  code = await asyncio.to_thread(ask, body['action'])
  return response({'ok': False, 'code': code, 'error': code}, 409) if code else response({'ok': True})


def register(app):
  app.router.add_get('/api/c3_agnos', get_status)
  app.router.add_get('/api/c3_agnos/report', get_report)
  app.router.add_post('/api/c3_agnos', act)
