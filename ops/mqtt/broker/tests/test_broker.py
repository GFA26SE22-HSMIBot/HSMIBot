"""Offline source, artifacts and mocked readiness tests. No Docker/services/sockets."""

import base64
from datetime import datetime, timezone, timedelta
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import socket
import ssl
import stat
import subprocess
import sys
import tempfile
from unittest import TestCase, mock

import yaml
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import NameOID, ExtendedKeyUsageOID

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import preflight as pf
import readiness
import verify_image_pin as pin

ROOT = Path(__file__).resolve().parents[1]


def password_lines():
    # Structural fixtures only: no password or real derived credential exists.
    b64 = lambda raw: base64.b64encode(raw).decode()
    return '\n'.join(user + ':$7$210000$' + b64(bytes([idx])*64) + '$' + b64(bytes([idx+2])*64)
                     for idx,user in enumerate(sorted(pf.USERS),1)) + '\n'


def valid_password_files():
    raw=password_lines().encode()
    # Include the standard +/ alphabet as well as all four canonical final data
    # characters (A/Q/g/w), not just repetitive byte fixtures.
    special=raw.replace(base64.b64encode(bytes([1])*64),base64.b64encode(bytes(range(192,256))))
    return {'valid':raw, 'no-final-newline':raw.rstrip(b'\n'),
            'reverse-order':b'\n'.join(reversed(raw.splitlines()))+b'\n', 'full-alphabet':special}


def invalid_password_files():
    raw=password_lines();first,*others=raw.splitlines();second='\n'.join(others)
    user,encoded=first.split(':');parts=encoded.split('$')
    robot=next(line for line in others if line.startswith('hsmibot-robot:'))
    cases={
        'empty':b'', 'one-user':(first+'\n').encode(), 'duplicate-file':(raw+raw).encode(),
        'duplicate-user':(first+'\n'+first+'\n').encode(),
        'unknown-user':raw.replace('hsmibot-robot','developer').encode(),
        'extra-user':(raw+'developer:'+encoded+'\n').encode(),
        'duplicate-hash':raw.replace(robot,'hsmibot-robot:'+encoded).encode(),
        'missing-telemetry':'\n'.join(l for l in raw.splitlines() if not l.startswith('hsmibot-robot-telemetry:')).encode(),
        'blank-line':(raw+'\n').encode(), 'crlf':raw.replace('\n','\r\n').encode(),
        'non-ascii':raw.encode()+b'\xff', 'nul':raw.replace('210000','210000\x00').encode(),
        'extra-colon':raw.replace(':', '::',1).encode(), 'no-colon':raw.replace(':','',1).encode(),
        'user-space':(' '+raw).encode(), 'trailing-space':raw.replace('==\n','== \n').encode(),
    }
    for label,algorithm in (
        ('plaintext','plaintext'), ('legacy-sha512','$6$'+parts[3]+'$'+parts[4]),
        ('argon2id','$argon2id$v=19$m=65536,t=3,p=1$'+parts[3]+'$'+parts[4]),
        ('version8','$8$argon2id$v=19$m=65536,t=3,p=1$'+parts[3]+'$'+parts[4]),
        ('passlib',encoded.replace('$7$','$pbkdf2-sha512$')), ('version07',encoded.replace('$7$','$07$'))):
        cases[label]=(user+':'+algorithm+'\n'+second+'\n').encode()
    for iterations in ('0','1','1000','10000','209999','210001','1000000','0210000',
                       '+210000','-210000','210000.0','210000x','210000 ',''):
        cases['iterations-'+iterations]=raw.replace('$210000$', '$'+iterations+'$',1).encode()
    for index,name in ((3,'salt'),(4,'digest')):
        for size in (0,12,16,32,63,65):
            changed=parts.copy();changed[index]=base64.b64encode(bytes([1])*size).decode()
            cases[name+'-length-'+str(size)]=(user+':'+('$'.join(changed))+'\n'+second+'\n').encode()
        for label,value in (
            ('missing-padding',parts[index].rstrip('=')), ('extra-padding',parts[index]+'='),
            ('bad-alphabet','.'+parts[index][1:]), ('url-alphabet','_'+parts[index][1:]),
            ('internal-padding','='+parts[index][1:]), ('noncanonical-bits',parts[index][:-3]+'B==')):
            changed=parts.copy();changed[index]=value
            cases[name+'-'+label]=(user+':'+('$'.join(changed))+'\n'+second+'\n').encode()
    cases['extra-field']=(user+':'+encoded+'$extra\n'+second+'\n').encode()
    return cases


def certificates(name=pf.TLS_NAME, expired=False, ca_key=None):
    now = datetime.now(timezone.utc)
    ca_key = ca_key or ec.generate_private_key(ec.SECP256R1())
    issuer = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME,'C6 offline test root')])
    ca = (x509.CertificateBuilder().subject_name(issuer).issuer_name(issuer).public_key(ca_key.public_key())
        .serial_number(x509.random_serial_number()).not_valid_before(now-timedelta(days=2))
        .not_valid_after(now+timedelta(days=365)).add_extension(x509.BasicConstraints(ca=True,path_length=1),True)
        .add_extension(x509.SubjectKeyIdentifier.from_public_key(ca_key.public_key()),False)
        .add_extension(x509.KeyUsage(True,False,False,False,False,True,True,False,False),True).sign(ca_key,hashes.SHA256()))
    key = ec.generate_private_key(ec.SECP256R1())
    leaf = (x509.CertificateBuilder().subject_name(x509.Name([x509.NameAttribute(NameOID.COMMON_NAME,name)]))
        .issuer_name(issuer).public_key(key.public_key()).serial_number(x509.random_serial_number())
        .not_valid_before(now-timedelta(days=2)).not_valid_after(now+timedelta(days=-1 if expired else 30))
        .add_extension(x509.BasicConstraints(ca=False,path_length=None),True)
        .add_extension(x509.SubjectAlternativeName([x509.DNSName(name)]),False)
        .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]),False)
        .add_extension(x509.AuthorityKeyIdentifier.from_issuer_public_key(ca_key.public_key()),False)
        .add_extension(x509.KeyUsage(True,False,False,False,False,False,False,False,False),True)
        .sign(ca_key,hashes.SHA256()))
    pem = lambda value:value.public_bytes(serialization.Encoding.PEM)
    key_raw = key.private_bytes(serialization.Encoding.PEM,serialization.PrivateFormat.PKCS8,serialization.NoEncryption())
    return pem(ca),pem(leaf),key_raw


class StaticTests(TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='c6-static-')
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)/'broker'
        shutil.copytree(ROOT,self.root,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))

    def test_default_static_validation_never_connects_or_spawns(self):
        with mock.patch('socket.create_connection',side_effect=AssertionError('network forbidden')), \
                mock.patch('subprocess.Popen',side_effect=AssertionError('process forbidden')):
            pf.static_check()
            out = io.StringIO()
            with mock.patch('sys.stdout',new=out):self.assertEqual(pf.main([]),0)
        report=json.loads(out.getvalue())
        self.assertFalse(report['broker_started'])
        self.assertFalse(report['network_tested'])
        self.assertFalse(report['live_ready'])

    def test_official_amd64_digest_chain_and_version(self):
        value=pin.verify()
        self.assertEqual(value['version'],'2.1.2')
        self.assertEqual(value['platform'],'linux/amd64')
        self.assertIn('@sha256:888af343ab81912c1f4a88cda46c687a2ce607ed3732754c36d8b8879d17a8b4',value['image'])
        self.assertEqual(value['image_layer_count_not_downloaded'],3)

    def test_changed_registry_evidence_rejected(self):
        for name in ('registry-index.json','registry-amd64-manifest.json','registry-amd64-config.json'):
            path=self.root/'evidence'/name
            before=path.read_bytes()
            path.write_bytes(before+b' ')
            with self.subTest(name=name),self.assertRaises(ValueError):pin.verify(self.root)
            path.write_bytes(before)

    def test_qos_tls_retain_queue_and_persistence_limits(self):
        config=pf.directives((ROOT/'mosquitto.conf').read_text())
        expected={'accept_protocol_versions':['5'],'max_qos':['1'],'retain_available':['false'],
            'message_size_limit':['4096'],'max_packet_size':['16384'],'max_queued_messages':['128'],
            'max_queued_bytes':['524288'],'max_inflight_messages':['8'],'persistent_client_expiration':['1d'],
            'persistence':['true'],'autosave_interval':['5'],'allow_anonymous':['false'],
            'use_username_as_clientid':['true'],'sys_interval':['0'],'tls_version':['tlsv1.2']}
        for key,value in expected.items():self.assertEqual(config[key],value)
        self.assertEqual(config['listener'],['8883 0.0.0.0'])

    def test_extra_plaintext_listener_plugin_bridge_include_rejected(self):
        path=self.root/'mosquitto.conf'
        original=path.read_text()
        for extra in ('listener 1883\n','allow_anonymous true\n','include_dir /tmp\n',
                      'connection legacy\n','plugin /unreviewed.so\n','max_queued_messages 0\n'):
            path.write_text(original+extra)
            with self.subTest(extra=extra),self.assertRaises(ValueError):pf.static_check(self.root)
        path.write_text(original)

    def test_exact_acl_and_no_additional_command_principal(self):
        self.assertEqual(pf.acl_grants((ROOT/'acl').read_text()),pf.expected_acl())
        self.assertEqual((ROOT/'acl').read_bytes(),(ROOT.parent/'acl.contract.example').read_bytes())
        original=(ROOT/'acl').read_text()
        for extra in ('\ntopic write hsmibot/v2/robots/hsmibot/commands\n',
                      '\nuser developer\ntopic write #\n', '\npattern write %c/#\n',
                      '\ntopic write hsmibot/v2/robots/hsmibot/step-results\n',
                      '\ntopic read hsmibot/v2/robots/hsmibot/cancels\n'):
            path=self.root/'acl';path.write_text(original+extra)
            with self.subTest(extra=extra),self.assertRaises(ValueError):pf.static_check(self.root)
        grants=pf.expected_acl();root='hsmibot/v2/robots/hsmibot/'
        # Telemetry can neither read commands nor forge receipts/results.
        self.assertEqual(grants['hsmibot-robot-telemetry'],{('write',root+'telemetry')})
        self.assertNotIn(('write',root+'telemetry'),grants['hsmibot-robot'])
        self.assertIn(('write',root+'cancels'),grants['hsmibot-backend-active'])

    def test_broker_compose_is_nonprivileged_manual_and_separate(self):
        compose=yaml.safe_load((ROOT/'compose.yaml').read_text())
        self.assertEqual(set(compose['services']),{'broker'})
        service=compose['services']['broker']
        self.assertEqual(service['user'],'1883:1883')
        self.assertEqual(service['restart'],'unless-stopped')
        self.assertEqual(service['profiles'],['broker-staging'])
        self.assertEqual(service['pull_policy'],'never')
        self.assertTrue(service['read_only'])
        self.assertEqual(service['cap_drop'],['ALL'])
        for name in ('privileged','devices','network_mode','depends_on'):
            self.assertNotIn(name,service)
        self.assertEqual(compose['name'],'hsmibot-c6-broker')
        self.assertEqual(compose['networks'],{'mqtt':{'driver':'bridge'}})
        self.assertEqual(service['networks'],['mqtt'])
        writable=[v for v in service['volumes'] if not v.get('read_only',False)]
        self.assertEqual([v['target'] for v in writable],['/mosquitto/data'])
        self.assertTrue(all(v['bind']['create_host_path'] is False for v in service['volumes']))

    def test_unsafe_compose_mutations_rejected(self):
        path=self.root/'compose.yaml';original=yaml.safe_load(path.read_text())
        for key,value in (('image','eclipse-mosquitto:latest'),('user','0:0'),('restart','always'),
                          ('privileged',True),('network_mode','host'),('devices',['/dev/rrc'])):
            data=json.loads(json.dumps(original));data['services']['broker'][key]=value
            path.write_text(yaml.safe_dump(data))
            with self.subTest(key=key),self.assertRaises(ValueError):pf.static_check(self.root)

    def test_external_dds_static_address_or_additional_network_is_rejected(self):
        path=self.root/'compose.yaml';original=yaml.safe_load(path.read_text())
        for network in ({'driver':'host'}, {'external':True,'name':'hsmibot-wait-staging'},
                        {'driver':'bridge','ipam':{'config':[{'subnet':'172.30.78.0/24'}]}}):
            data=json.loads(json.dumps(original));data['networks']['mqtt']=network
            path.write_text(yaml.safe_dump(data))
            with self.subTest(network=network),self.assertRaises(ValueError):pf.static_check(self.root)
        for networks in (['mqtt','wait-staging'], {'mqtt':{'ipv4_address':'172.30.78.4'}}):
            data=json.loads(json.dumps(original));data['services']['broker']['networks']=networks
            path.write_text(yaml.safe_dump(data))
            with self.subTest(networks=networks),self.assertRaises(ValueError):pf.static_check(self.root)

    def test_host_publication_and_identity_cannot_be_broadened(self):
        path=self.root/'compose.yaml';original=yaml.safe_load(path.read_text())
        self.assertEqual(original['services']['broker']['ports'],
            [dict(target=8883,published='8883',host_ip=pf.BROKER_IP,protocol='tcp')])
        for address in ('0.0.0.0','::','192.168.1.62','100.101.102.103','${C6_BROKER_BIND_IP}'):
            data=json.loads(json.dumps(original));data['services']['broker']['ports'][0]['host_ip']=address
            path.write_text(yaml.safe_dump(data))
            with self.subTest(address=address),self.assertRaises(ValueError):pf.static_check(self.root)
        for key,value in (('C6_BROKER_ENABLED','true'),('C6_BROKER_BIND_IP','0.0.0.0'),
                          ('C6_BROKER_LAN_APPROVED','true'),('C6_BROKER_TLS_NAME','mosquitto')):
            data=json.loads(json.dumps(original));data['services']['broker']['environment'][key]=value
            path.write_text(yaml.safe_dump(data))
            with self.subTest(key=key),self.assertRaises(ValueError):pf.static_check(self.root)

    def test_default_environment_blocks_startup_and_contains_no_password(self):
        env=pf.env_file(ROOT/'.env.example')
        self.assertEqual(env['C6_BROKER_ENABLED'],'false')
        self.assertEqual(env['C6_BROKER_BIND_IP'],pf.BROKER_IP)
        self.assertEqual(env['C6_BROKER_TLS_NAME'],pf.TLS_NAME)
        self.assertEqual(env['C6_BROKER_PASSWORD_FILE'],'')
        self.assertNotIn('PASSWORD',env)
        self.assertEqual(pf.network_settings(env),(pf.BROKER_IP,pf.TLS_NAME))
        with self.assertRaises(ValueError):pf.deployment_check(env)

    def test_healthcheck_uses_no_identity_credentials_or_new_topic(self):
        source=(ROOT/'healthcheck.sh').read_text()
        self.assertIn('/proc/1/comm',source)
        self.assertIn('/proc/net/tcp',source)
        for token in ('mosquitto_sub','mosquitto_pub','$SYS/','passwords','hsmibot-backend-active','hsmibot-robot'):
            self.assertNotIn(token,source)

    def test_entrypoint_refuses_disabled_uid_and_extra_users_before_exec(self):
        source=(ROOT/'entrypoint.sh').read_text()
        self.assertLess(source.index('C6_BROKER_DISABLED'),source.index('exec /usr/sbin/mosquitto'))
        self.assertIn('1883:1883',source)
        self.assertIn('NR!=3',source)
        self.assertIn('sha256sum -c',source)
        self.assertNotIn('chown',source)
        self.assertNotIn('docker ',source)


class ArtifactTests(TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(prefix='c6-artifacts-')
        self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)
        self.env={key:'' for key in pf.KEYS}
        self.env.update(C6_BROKER_ENABLED='false',C6_BROKER_LAN_APPROVED='false',
            C6_BROKER_BIND_IP=pf.BROKER_IP,C6_BROKER_TLS_NAME=pf.TLS_NAME)
        self.ca,self.chain,self.key=certificates()

    def test_only_approved_pi_tailscale_binding_allowed(self):
        self.assertEqual(pf.network_settings(self.env)[0],pf.BROKER_IP)
        for value in ('0.0.0.0','127.0.0.1','8.8.8.8','169.254.1.1','::','100.128.0.1','192.168.1.2','100.101.102.103'):
            with self.subTest(value=value),self.assertRaises(ValueError):pf.network_settings(dict(self.env,C6_BROKER_BIND_IP=value))
        with self.assertRaises(ValueError):pf.network_settings(dict(self.env,C6_BROKER_BIND_IP='192.168.1.2',C6_BROKER_LAN_APPROVED='true'))
        with self.assertRaises(ValueError):pf.network_settings(dict(self.env,C6_BROKER_LAN_APPROVED='true'))
        with self.assertRaises(ValueError):pf.network_settings(dict(self.env,C6_BROKER_BIND_IP='172.30.78.1',C6_BROKER_LAN_APPROVED='true'))

    def test_actual_dns_name_required_and_docker_hostname_not_substituted(self):
        for name in ('localhost','mosquitto','broker.staging.example','thing.invalid','100.101.102.103','https://pi.ts.net','*.tail.ts.net','different.ts.net'):
            with self.subTest(name=name),self.assertRaises(ValueError):pf.network_settings(dict(self.env,C6_BROKER_TLS_NAME=name))

    def test_exact_three_encoded_password_principals(self):
        for label,raw in valid_password_files().items():
            with self.subTest(label=label):self.assertEqual(pf.password_users(raw),pf.USERS)

    def test_weak_unsupported_malformed_and_unexpected_password_records_rejected(self):
        for label,raw in invalid_password_files().items():
            with self.subTest(label=label),self.assertRaises(ValueError):pf.password_users(raw)

    def test_entrypoint_awk_matches_python_password_policy_without_broker(self):
        # Execute only the actual credential-check AWK program, never the shell
        # entrypoint, Mosquitto, Docker, TLS or any credential generation tool.
        source=(ROOT/'entrypoint.sh').read_text()
        program=source.split("awk -F: '",1)[1].split("' /run/broker/passwords",1)[0]
        cases=[(label,value,0) for label,value in valid_password_files().items()]
        cases.extend((label,value,1) for label,value in invalid_password_files().items())
        commands=[['awk']]
        if shutil.which('busybox'):
            commands.append(['busybox','awk'])
        for command in commands:
            for label,value,status in cases:
                with self.subTest(awk=command,label=label):
                    result=subprocess.run(command+['-F:',program],input=value,
                        capture_output=True,timeout=5,env=dict(os.environ,LC_ALL='C'))
                    self.assertEqual(result.returncode,status,result.stderr.decode(errors='replace'))
                    self.assertEqual(result.stdout,b'')

    def test_private_files_are_read_only_and_permissions_enforced(self):
        path=self.root/'passwords';path.write_bytes(password_lines().encode());path.chmod(0o600)
        before=path.read_bytes()
        self.assertEqual(pf.file_bytes(path,private=True,owner=os.getuid()),before)
        self.assertEqual(path.read_bytes(),before)
        path.chmod(0o644)
        with self.assertRaises(ValueError):pf.file_bytes(path,private=True,owner=os.getuid())
        path.chmod(0o600)
        link=self.root/'link';link.symlink_to(path)
        with self.assertRaises(ValueError):pf.file_bytes(link,private=True,owner=os.getuid())
        with self.assertRaises(ValueError):pf.file_bytes(self.root)
        with self.assertRaises(ValueError):pf.file_bytes(path,limit=1)

    def test_offline_certificate_hostname_chain_dates_and_key_match(self):
        with mock.patch('socket.create_connection',side_effect=AssertionError('network forbidden')):
            fingerprints=pf.certificates(self.ca,self.chain,self.key,pf.TLS_NAME)
        self.assertEqual(len(fingerprints),1)
        self.assertEqual(len(fingerprints[0]),64)
        for name in ('mosquitto','raspberrypi.local','different.tail.ts.net'):
            with self.subTest(name=name),self.assertRaises(Exception):pf.certificates(self.ca,self.chain,self.key,name)
        other=certificates()
        with self.assertRaises(ValueError):pf.certificates(self.ca,self.chain,other[2],pf.TLS_NAME)
        with self.assertRaises(Exception):pf.certificates(other[0],self.chain,self.key,pf.TLS_NAME)
        expired=certificates(expired=True)
        with self.assertRaises(Exception):pf.certificates(*expired,pf.TLS_NAME)

    def test_expiring_certificates_are_blocked_before_live_start(self):
        with self.assertRaises(Exception):
            pf.certificates(self.ca,self.chain,self.key,pf.TLS_NAME,datetime.now(timezone.utc)+timedelta(days=29,hours=12))

    def test_env_parser_rejects_extra_duplicate_and_expansion_keys(self):
        path=self.root/'env';valid=''.join(key+'='+value+'\n' for key,value in self.env.items())
        path.write_text(valid);self.assertEqual(pf.env_file(path),self.env)
        for extra in ('DOCKER_HOST=tcp://public\n','C6_BROKER_ENABLED=true\n','C6_BROKER_KEY_FILE=$(cat secret)\n'):
            path.write_text(valid+extra)
            with self.assertRaises(ValueError):pf.env_file(path)

    def test_complete_deployment_artifacts_validate_without_runtime_or_mutation(self):
        directory=self.root/'data';directory.mkdir(mode=0o700)
        self.env['C6_BROKER_DATA_DIR']=str(directory)
        for suffix,raw in (('PASSWORD_FILE',password_lines().encode()),('CA_FILE',self.ca),
                           ('CERT_FILE',self.chain),('KEY_FILE',self.key)):
            path=self.root/suffix;path.write_bytes(raw);path.chmod(0o600)
            self.env['C6_BROKER_'+suffix]=str(path)
        # Model the Pi's UID 1883 metadata without changing host ownership.
        original_lstat=Path.lstat;original_fstat=os.fstat
        def owner(value):
            fields=list(value);fields[4]=1883
            return os.stat_result(fields)
        def broker_lstat(path):return owner(original_lstat(path))
        before={path.name:path.read_bytes() for path in self.root.iterdir() if path.is_file()}
        with mock.patch.object(Path,'lstat',broker_lstat),mock.patch('os.fstat',side_effect=lambda fd:owner(original_fstat(fd))), \
                mock.patch('socket.create_connection',side_effect=AssertionError('network forbidden')), \
                mock.patch('subprocess.Popen',side_effect=AssertionError('process forbidden')):
            fingerprints=pf.deployment_check(self.env)
        self.assertEqual(len(fingerprints),1)
        after={path.name:path.read_bytes() for path in self.root.iterdir() if path.is_file()}
        self.assertEqual(before,after)

    def test_artifact_failures_are_redacted_and_never_start_runtime(self):
        path=self.root/'env';path.write_text('private-password-data')
        out=io.StringIO()
        with mock.patch('sys.stdout',new=out),mock.patch('socket.create_connection',side_effect=AssertionError('forbidden')):
            self.assertEqual(pf.main(['--env-file',str(path)]),2)
        self.assertNotIn('private-password-data',out.getvalue())


class ReadinessTests(TestCase):
    def env(self):
        return dict(C6_BROKER_ENABLED='true',C6_BROKER_BIND_IP=pf.BROKER_IP,
            C6_BROKER_LAN_APPROVED='false',C6_BROKER_TLS_NAME=pf.TLS_NAME,C6_BROKER_CA_FILE='/offline/ca.pem')

    def test_default_probe_requires_explicit_network_opt_in(self):
        with mock.patch('socket.create_connection') as connect,mock.patch('sys.stdout',new=io.StringIO()):
            self.assertEqual(readiness.main(['--env-file','/does/not/exist']),2)
        connect.assert_not_called()

    def test_mocked_tls_probe_does_not_take_over_any_authenticated_principal(self):
        client=mock.MagicMock();client.__enter__.return_value=client
        client.recv.side_effect=[b'\x20',b'\x03',b'\x00\x87\x00']
        context=ssl.create_default_context();context=mock.Mock(wraps=context)
        context.wrap_socket=mock.Mock(return_value=client)
        raw=mock.MagicMock()
        with mock.patch('ssl.create_default_context',return_value=context), \
                mock.patch('socket.create_connection',return_value=raw) as connect:
            result=readiness.anonymous_probe(self.env())
        self.assertIn('ANONYMOUS_DENIED',result)
        connect.assert_called_once_with((pf.TLS_NAME,8883),timeout=5)
        self.assertTrue(context.check_hostname)
        self.assertEqual(context.verify_mode,ssl.CERT_REQUIRED)
        packet=client.sendall.call_args.args[0]
        self.assertEqual(packet[0],0x10)  # CONNECT only; no publish/subscribe.
        self.assertEqual(packet[9],0x02)  # Clean start; no username/password/Will flags.
        self.assertNotIn(b'hsmibot-backend-active',packet)
        self.assertNotIn(b'hsmibot-robot',packet)

    def test_anonymous_acceptance_and_bad_response_fail_closed(self):
        for reply in (b'\x00\x00\x00',b'\x01\x87\x00'):
            client=mock.MagicMock();client.__enter__.return_value=client
            client.recv.side_effect=[b'\x20',b'\x03',reply]
            context=mock.Mock();context.wrap_socket.return_value=client
            with mock.patch('ssl.create_default_context',return_value=context), \
                    mock.patch('socket.create_connection',return_value=mock.MagicMock()),self.assertRaises(ValueError):
                readiness.anonymous_probe(self.env())
