"""Mixer/default commands are synthetic; no real audio device is changed."""
from pathlib import Path
from types import SimpleNamespace
import subprocess

import pytest
from lerobot_robot_sourccey import setup_audio


@pytest.fixture
def mixer_case(tmp_path, monkeypatch):
    monkeypatch.setattr(setup_audio.shutil, 'which', lambda name: '/usr/bin/'+name if '/' not in name else None)
    monkeypatch.setattr(setup_audio.os, 'geteuid', lambda: 1000)
    monkeypatch.setattr(setup_audio, '_set_session_output_volume', lambda *_: True)
    calls=[]
    controls="""numid=3,iface=MIXER,name='Mic Playback Switch'
numid=4,iface=MIXER,name='Mic Playback Volume'
numid=5,iface=MIXER,name='Speaker Playback Switch'
numid=6,iface=MIXER,name='Speaker Playback Volume'
numid=7,iface=MIXER,name='Mic Capture Switch'
numid=8,iface=MIXER,name='Mic Capture Volume'
numid=9,iface=MIXER,name='Mic Boost Playback Volume'
"""
    def run(args, **kwargs):
        calls.append(args)
        if args[-1]=='-l':return SimpleNamespace(returncode=0,stdout='card 2: Device [USB Audio], device 0: USB Audio\n',stderr='')
        if args[-1]=='controls':return SimpleNamespace(returncode=0,stdout=controls,stderr='')
        return SimpleNamespace(returncode=0,stdout='',stderr='')
    monkeypatch.setattr(setup_audio.subprocess, 'run', run)
    return calls,tmp_path


def test_max_speaker_volume_is_saved_without_mic_monitor_or_capture_changes(mixer_case):
    calls,home=mixer_case
    assert setup_audio.set_robot_playback_volume(print_status=lambda _:None,target_home=home)
    writes=[args for args in calls if 'cset' in args]
    assert writes==[['/usr/bin/amixer','-c','Device','cset','numid=5','on'],
                    ['/usr/bin/amixer','-c','Device','cset','numid=6','100%']]
    assert calls[-1]==['sudo','/usr/bin/alsactl','store','Device']


def test_speaker_volume_failure_does_not_report_success(mixer_case,monkeypatch):
    def fail(args,**kwargs):raise subprocess.CalledProcessError(1,args)
    monkeypatch.setattr(setup_audio.subprocess,'run',fail)
    assert not setup_audio.set_robot_playback_volume(print_status=lambda _:None,target_home=mixer_case[1])


def test_speaker_volume_preview_has_no_commands_or_files(tmp_path,monkeypatch):
    monkeypatch.setattr(setup_audio.subprocess,'run',lambda *_a,**_k:pytest.fail('dry run must not touch mixers'))
    messages=[]
    assert setup_audio.set_robot_playback_volume(print_status=messages.append,dry_run=True,target_home=tmp_path)
    assert any('100%' in message for message in messages)
    assert not list(tmp_path.iterdir())


def test_wireplumber_defaults_and_live_sink_only_change_playback(tmp_path,monkeypatch):
    monkeypatch.setattr(setup_audio.shutil,'which',lambda name:'/usr/bin/wpctl' if name=='wpctl' else None)
    calls=[]
    current,saved=0.064,None
    def run(args,**kwargs):
        nonlocal current,saved
        calls.append((args,kwargs))
        assert '--version' not in args, 'wpctl does not have a version flag'
        if args[1:]==['settings','device.routes.default-sink-volume','1.0']:current=1.0
        if args[1:]==['settings','--save','device.routes.default-sink-volume']:saved=current
        output=f'Value: {current}'+(f' (Saved: {saved})' if saved is not None else '')
        return SimpleNamespace(returncode=0,stdout=output,stderr='')
    monkeypatch.setattr(setup_audio.subprocess,'run',run)
    assert setup_audio._set_session_output_volume(tmp_path,None,lambda _:None)
    path=tmp_path/'.config/wireplumber/wireplumber.conf.d/60-sourccey-playback-volume.conf'
    assert 'device.routes.default-sink-volume = 1.0' in path.read_text()
    assert 'source' not in path.read_text()
    assert any(args[1:]==['set-volume','--limit','1.0','@DEFAULT_AUDIO_SINK@','1.0'] for args,_ in calls)
    assert any(args[1:]==['settings','--save','device.routes.default-sink-volume'] for args,_ in calls)
    assert all('@DEFAULT_AUDIO_SOURCE@' not in args for args,_ in calls)


def test_root_setup_targets_invoking_users_audio_session(tmp_path,monkeypatch):
    monkeypatch.setattr(setup_audio.shutil,'which',lambda name:'/usr/bin/wpctl')
    monkeypatch.setattr(setup_audio.os,'chown',lambda *_:None)
    options=[]
    def run(args,**kwargs):
        options.append(kwargs)
        return SimpleNamespace(returncode=0,stdout='Value: 1.0 (Saved: 1.0)\n',stderr='')
    monkeypatch.setattr(setup_audio.subprocess,'run',run)
    assert setup_audio._set_session_output_volume(tmp_path,(1234,1234),lambda _:None)
    assert all(value['user']==1234 and value['group']==1234 for value in options)
    assert all(value['env']['XDG_RUNTIME_DIR']=='/run/user/1234' for value in options)
    assert (tmp_path/'.config/wireplumber/wireplumber.conf.d/60-sourccey-playback-volume.conf').exists()


def test_missing_speaker_is_reported_without_failing_headless_install(mixer_case,monkeypatch):
    messages=[]
    monkeypatch.setattr(setup_audio.subprocess,'run',lambda *_a,**_k:SimpleNamespace(returncode=1,stdout='',stderr='no soundcards'))
    assert setup_audio.set_robot_playback_volume(print_status=messages.append,target_home=mixer_case[1])
    assert any('No ALSA playback card' in message for message in messages)


@pytest.mark.parametrize('version',['wireplumber 0.5.8','wireplumber\nCompiled with libwireplumber 0.5'])
def test_headless_wireplumber_defaults_are_prepared_before_user_login(tmp_path,monkeypatch,version):
    monkeypatch.setattr(setup_audio.shutil,'which',lambda name:'/usr/bin/'+name)
    def run(args,**kwargs):
        if args[0].endswith('/wireplumber') and args[-1]=='--version':
            return SimpleNamespace(returncode=0,stdout=version,stderr='')
        assert 'set-volume' not in args and '--save' not in args
        return SimpleNamespace(returncode=1,stdout='',stderr='No audio session')
    monkeypatch.setattr(setup_audio.subprocess,'run',run)
    assert setup_audio._set_session_output_volume(tmp_path,None,lambda _:None)
    assert 'default-sink-volume = 1.0' in (tmp_path/'.config/wireplumber/wireplumber.conf.d/60-sourccey-playback-volume.conf').read_text()


def test_unconfirmed_default_does_not_claim_setup_success(tmp_path,monkeypatch):
    monkeypatch.setattr(setup_audio.shutil,'which',lambda name:'/usr/bin/'+name)
    monkeypatch.setattr(setup_audio.time,'sleep',lambda _:None)
    monkeypatch.setattr(setup_audio.subprocess,'run',lambda *_a,**_k:SimpleNamespace(returncode=0,stdout='Value: 0.064 (Saved: 0.064)',stderr=''))
    assert not setup_audio._set_session_output_volume(tmp_path,None,lambda _:None)
