"""배포판 기본 파라미터 파일(nav2_bringup, slam_toolbox)에 우리 로봇 값만 덮어쓰기.

ROS 2 배포판(Humble/Jazzy/...)마다 Nav2 기본 파라미터 구조·플러그인 이름이 다르다.
그래서 파라미터 파일을 통째로 들고 다니지 않고, 설치된 배포판의 기본 파일을 읽어
config/*_overrides.yaml 에 적은 값만 바꾼다.

overrides 형식:
  <최상위 노드 이름 또는 '*'>:
    <파라미터 이름>: <값>
노드 안 어느 깊이에 있든 이름이 같은 키를 모두 바꾼다. **기본 파일에 없는 키는 추가하지 않는다**
(다른 배포판의 컨트롤러 키 — 예: DWB 의 max_vel_x, MPPI 의 vx_max — 를 한 파일에 같이 적어도 된다).
"""
import copy
import tempfile

import yaml


def _patch_tree(node, params, path, changes):
    if isinstance(node, dict):
        for k, v in node.items():
            p = f'{path}.{k}'
            if k in params and not isinstance(v, dict):
                new = params[k]
                if v != new:
                    node[k] = copy.deepcopy(new)
                    changes.append((p, v, new))
            else:
                _patch_tree(v, params, p, changes)


def patch_params(base: dict, overrides: dict):
    """base 를 복사해 overrides 를 적용. (결과, [(경로, 이전값, 새값), ...]) 반환."""
    out = copy.deepcopy(base)
    changes = []
    for top, params in (overrides or {}).items():
        if not params:
            continue
        if top == '*':
            for name, sub in out.items():
                _patch_tree(sub, params, name, changes)
        elif top in out:
            _patch_tree(out[top], params, top, changes)
    return out, changes


def patch_file(base_path: str, overrides_path: str, prefix: str = 'params_'):
    """두 파일을 읽어 적용한 결과를 임시 파일로 쓰고 (경로, changes) 반환."""
    with open(base_path) as f:
        base = yaml.safe_load(f) or {}
    with open(overrides_path) as f:
        overrides = yaml.safe_load(f) or {}
    out, changes = patch_params(base, overrides)
    tmp = tempfile.NamedTemporaryFile('w', prefix=prefix, suffix='.yaml', delete=False)
    with tmp:
        yaml.safe_dump(out, tmp, sort_keys=False)
    return tmp.name, changes
