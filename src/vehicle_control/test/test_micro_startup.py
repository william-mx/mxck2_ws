"""Exercise reset sequencing with real launch events and a fake J-Link."""

import importlib.util
import os
from pathlib import Path
import subprocess

import pytest
from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, OpaqueFunction, SetLaunchConfiguration, TimerAction
from launch.events import Shutdown


@pytest.mark.parametrize('reset_code, existing, reset_enabled', [(0, False, True), (7, False, True), (0, True, True), (0, False, False)])
def test_micro_startup(tmp_path, monkeypatch, reset_code, existing, reset_enabled):
    spec = importlib.util.spec_from_file_location('micro_launch', Path(__file__).parents[1] / 'launch/micro_launch.py')
    micro = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(micro)
    calls = tmp_path / 'reset-calls'
    fake_jlink = tmp_path / 'JLinkExe'
    fake_jlink.write_text(f'#!/bin/sh\nwhile [ "$#" -gt 0 ]; do\n'
                          f'  if [ "$1" = "-CommandFile" ]; then cat "$2" >> "{calls}"; break; fi\n'
                          f'  shift\ndone\nexit {reset_code}\n')
    fake_jlink.chmod(0o755)
    monkeypatch.setenv('JLINK_EXE', str(fake_jlink))
    monkeypatch.setenv('PATH', str(Path(__file__).parents[3] / 'scripts') + ':' + os.environ['PATH'])
    monkeypatch.setattr(micro.subprocess, 'run', lambda *a, **kw: subprocess.CompletedProcess(a, 0, '/MXcarkit\n' if existing else '', ''))
    agents = []

    def fake_agent(**kwargs):
        agent = ExecuteProcess(cmd=['sleep', '60'])
        agents.append(agent)
        return agent

    monkeypatch.setattr(micro, 'Node', fake_agent)
    observed = {}

    def inspect_ready(context):
        observed['ready'] = context.locals.micro_startup['ready']
        return [EmitEvent(event=Shutdown(reason='test complete'))]

    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        SetLaunchConfiguration('reset_micro', str(reset_enabled).lower()),
        micro.generate_launch_description(),
        TimerAction(period=3.0, actions=[OpaqueFunction(function=inspect_ready)]),
    ]))
    service.run()

    assert len(agents) == (0 if existing else 1)
    assert calls.exists() == (not existing and reset_enabled)
    if calls.exists():
        assert calls.read_text() == 'reset\ngo\nexit\n'
    if reset_code and not existing and reset_enabled:
        # Failure shuts down before the readiness observer can run.
        assert observed == {}
        assert service.context.locals.micro_startup['ready'] is False
    else:
        assert observed['ready'] is True
