# Copyright 2026 Keita Sekiguchi / nop
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""overrides の合成規則。launch も DDS も立てない."""

import importlib.util
import os
from pathlib import Path
import tempfile
import unittest

import pytest


def _load_overlay():
    try:
        from daifuku_config import overlay as module
        return module
    except ImportError:
        path = (
            Path(__file__).resolve().parents[1] / 'daifuku_config' / 'overlay.py'
        )
        spec = importlib.util.spec_from_file_location('daifuku_overlay', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module


_overlay_mod = _load_overlay()
audit_tree = _overlay_mod.audit_tree
check_sections = _overlay_mod.check_sections
config_files = _overlay_mod.config_files
fragment_owners = _overlay_mod.fragment_owners
load = _overlay_mod.load
overlay = _overlay_mod.overlay
reject_unknown_nodes = _overlay_mod.reject_unknown_nodes
select = _overlay_mod.select


def test_fragment_owners_rejects_duplicate_node_in_one_file(tmp_path: Path) -> None:
    fragment = tmp_path / 'navigation.yaml'
    fragment.write_text(
        'vi_planner:\n  ros__parameters:\n    map_scale: 2\n'
        'vi_planner:\n  ros__parameters:\n    local_cpu_share: 0.6\n',
        encoding='utf-8',
    )

    with pytest.raises(_overlay_mod.yaml.YAMLError, match='duplicate key'):
        fragment_owners([str(fragment)])


@pytest.mark.parametrize('section', [42, False, 0, '', [], ['vi_planner']])
def test_audit_tree_reports_invalid_package_section(
    tmp_path: Path, section: int | bool | str | list[str],
) -> None:
    site = tmp_path / 'sites' / 'example'
    site.mkdir(parents=True)
    path = site / 'overrides.yaml'
    path.write_text(
        _overlay_mod.yaml.safe_dump({'daifuku_navigation': section}),
        encoding='utf-8',
    )

    problems = audit_tree(str(tmp_path))

    assert len(problems) == 1
    assert str(path) in problems[0]
    assert 'daifuku_navigation' in problems[0]


def test_load_preserves_yaml_merge_override(tmp_path: Path) -> None:
    path = tmp_path / 'params.yaml'
    path.write_text(
        'defaults: &defaults\n  map_scale: 2\n'
        'vi_planner:\n  ros__parameters:\n'
        '    <<: *defaults\n    map_scale: 3\n',
        encoding='utf-8',
    )

    body = load(path)

    assert body['vi_planner']['ros__parameters']['map_scale'] == 3


def test_load_preserves_nested_merge_alias(tmp_path: Path) -> None:
    path = tmp_path / 'params.yaml'
    path.write_text(
        'holder:\n  defaults: &defaults\n'
        '    <<: {map_scale: 2}\n    map_scale: 3\n'
        'vi_planner:\n  <<: *defaults\n'
        'another:\n  <<: *defaults\n',
        encoding='utf-8',
    )

    body = load(path)

    assert body['holder']['defaults'] == {'map_scale': 3}
    assert body['vi_planner'] == {'map_scale': 3}
    assert body['another'] == {'map_scale': 3}


def test_load_rejects_duplicate_nodes_in_inline_merge(tmp_path: Path) -> None:
    path = tmp_path / 'params.yaml'
    path.write_text(
        '<<: {vi_planner: {ros__parameters: {map_scale: 2}}, '
        'vi_planner: {ros__parameters: {map_scale: 3}}}\n',
        encoding='utf-8',
    )

    with pytest.raises(_overlay_mod.yaml.YAMLError, match='duplicate key'):
        load(path)


class OverlayTest(unittest.TestCase):

    def test_map_heartbeat_timeout_matches_navigation(self):
        root = Path(__file__).resolve().parents[1]
        settings = load(root / 'navigation' / 'lifecycle_bond.yaml')
        timeout = settings['lifecycle_manager_map']['ros__parameters']['bond_timeout']
        self.assertEqual(timeout, 60.0)
        self.assertEqual(
            timeout,
            settings['lifecycle_manager_navigation']['ros__parameters']['bond_timeout'],
        )

    def test_overlay_deep_merges_dicts_and_replaces_lists(self):
        base = {'vi_planner': {'ros__parameters': {
            'map_scale': 1,
            'action_forward_m': [0.5, 0.0],
        }}}
        extra = {'vi_planner': {'ros__parameters': {
            'map_scale': 2,
            'action_forward_m': [0.8],
        }}}
        overlay(base, extra)
        params = base['vi_planner']['ros__parameters']
        self.assertEqual(params['map_scale'], 2)
        self.assertEqual(params['action_forward_m'], [0.8])

    def test_check_sections_rejects_unknown_package(self):
        with self.assertRaises(RuntimeError) as caught:
            check_sections({'daifuku_stak': {}}, 'overrides:19f')
        self.assertIn('知らないパッケージ名', str(caught.exception))

    def test_check_sections_accepts_site_and_known_packages(self):
        check_sections(
            {'site': {'map': {}}, 'daifuku_navigation': {'emcl2': {}}},
            'ok',
        )

    def test_select_returns_subtree(self):
        body = {'daifuku_navigation': {'emcl2': {'ros__parameters': {'x': 1}}}}
        selected = select(body, 't', 'daifuku_navigation')
        self.assertEqual(selected['emcl2']['ros__parameters']['x'], 1)
        self.assertEqual(select(body, 't', 'daifuku_robot'), {})

    def test_reject_unknown_nodes(self):
        with tempfile.TemporaryDirectory() as tmp:
            declared = Path(tmp) / 'emcl2.yaml'
            declared.write_text('emcl2:\n  ros__parameters: {}\n', encoding='utf-8')
            reject_unknown_nodes([('ov', {'emcl2': {}})], set(), tmp)
            with self.assertRaises(RuntimeError) as caught:
                reject_unknown_nodes([('ov', {'emcl3': {}})], set(), tmp)
            self.assertIn('emcl3', str(caught.exception))

    def test_config_files_skips_unreadable(self):
        with tempfile.TemporaryDirectory() as tmp:
            real = Path(tmp) / 'ok.yaml'
            real.write_text('n: {}\n', encoding='utf-8')
            found, stale = config_files(tmp)
            self.assertEqual([os.path.basename(p) for p in found], ['ok.yaml'])
            self.assertEqual(stale, [])

    def test_fragment_owners_detects_duplicate(self):
        with tempfile.TemporaryDirectory() as tmp:
            a = Path(tmp) / 'a.yaml'
            b = Path(tmp) / 'b.yaml'
            a.write_text('same:\n  ros__parameters: {}\n', encoding='utf-8')
            b.write_text('same:\n  ros__parameters: {}\n', encoding='utf-8')
            with self.assertRaises(RuntimeError) as caught:
                fragment_owners([str(a), str(b)])
            self.assertIn('same', str(caught.exception))

    def test_audit_tree_accepts_repo_config(self):
        root = Path(__file__).resolve().parents[3] / 'src' / 'daifuku_config'
        if not root.is_dir():
            self.skipTest('src/daifuku_config が無い')
        problems = audit_tree(str(root))
        self.assertEqual(problems, [], '\n'.join(problems))

    def test_load_empty_is_dict(self):
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as handle:
            handle.write('')
            path = handle.name
        try:
            self.assertEqual(load(path), {})
        finally:
            os.unlink(path)

    def test_navigation_layers_use_supported_vi_parameters(self):
        root = Path(__file__).resolve().parents[1]
        removed = {
            'goal_tolerance_xy', 'goal_tolerance_deg', 'waypoint_pause_sec',
            'safety_radius', 'safety_radius_penalty',
            'boundary_recovery_radius_m', 'boundary_recovery_blind_rear_deg',
        }
        for path in sorted((root / 'sites').glob('*/overrides.yaml')):
            site = path.parent.name
            with self.subTest(site=site):
                base = load(root / 'navigation' / 'vi_planner.yaml')
                extra = load(path).get('daifuku_navigation', {})
                overlay(base, extra)
                params = base['vi_planner']['ros__parameters']
                self.assertFalse(removed.intersection(params))
                self.assertEqual(params['scan_penalty_radius'], 0.4)
                self.assertEqual(params['scan_penalty'], 10000)
                map_radius = 0.0 if site in {'tsukuba2026', 'tsudanuma', 'tsudanuma_exp'} else 0.4
                self.assertEqual(params['map_penalty_radius'], map_radius)
                self.assertEqual(params['map_penalty'], 10000)
                extension_radius = 2.0 if site == 'tsukuba2026' else 0.0
                self.assertEqual(params['map_extension_radius'], extension_radius)
                if site in {'tsudanuma', 'tsudanuma_exp', 'tsukuba2026'}:
                    self.assertFalse(params['waypoint_prefetch'])
                    self.assertFalse(params['early_start'])
                    self.assertLess(params['value_publish_interval_ms'], 0)
                if site == 'tsukuba2026':
                    reference = load(root / 'navigation' / 'vi_planner.yaml')
                    overlay(
                        reference,
                        load(root / 'sites' / 'tsudanuma' / 'overrides.yaml')[
                            'daifuku_navigation'
                        ],
                    )
                    expected = reference['vi_planner']['ros__parameters']
                    self.assertEqual(params['map_scale'], 1)
                    expected.update(
                        map_scale=1, compact_ram_limit_mb=5500, map_extension_radius=2.0,
                    )
                    self.assertEqual(params, expected)


if __name__ == '__main__':
    unittest.main()
