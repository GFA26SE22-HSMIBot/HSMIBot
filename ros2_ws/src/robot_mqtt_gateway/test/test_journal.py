"""Offline durability, namespace, ownership, bounds and singleton checks."""

from dataclasses import replace
import json
import os
from pathlib import Path
import sqlite3
import stat
import tempfile
from unittest import mock

from helpers import GatewayCase, command
from robot_mqtt_gateway.journal import Journal
from robot_mqtt_gateway.protocol import Rejected, message


class JournalTests(GatewayCase):
    def test_sqlite_full_sync_wal_and_private_state(self):
        self.assertEqual(self.journal.db.execute('PRAGMA synchronous').fetchone()[0],2)
        self.assertEqual(self.journal.db.execute('PRAGMA journal_mode').fetchone()[0],'wal')
        for path in self.directory.iterdir():self.assertEqual(stat.S_IMODE(path.stat().st_mode),0o600)

    def test_single_instance_lock_blocks_second_gateway_and_releases_on_close(self):
        with self.assertRaisesRegex(Rejected,'GATEWAY_ALREADY_RUNNING'):Journal(self.config)
        self.journal.close()
        other=Journal(self.config)
        other.close()

    def test_namespace_change_requires_new_state_directory(self):
        self.journal.close()
        for changes in (dict(broker_host='another.example'),dict(topic_prefix='isolated/v1')):
            with self.assertRaisesRegex(Rejected,'JOURNAL_NAMESPACE_MISMATCH'):
                Journal(replace(self.config,**changes))

    def test_v1_journal_is_never_reused_by_v2(self):
        self.journal.close()
        db=sqlite3.connect(self.directory/'journal.sqlite3')
        with db:db.execute("UPDATE metadata SET value='1' WHERE key='version'")
        db.close()
        with self.assertRaisesRegex(Rejected,'JOURNAL_NAMESPACE_MISMATCH'):
            Journal(self.config)

    def test_result_immutability_and_tombstone_survive_ack_and_restart(self):
        row=self.complete()
        value=json.loads(row['result'])
        self.assertFalse(self.journal.result(1,value))
        with self.assertRaisesRegex(Rejected,'IMMUTABLE_RESULT_CONFLICT'):
            self.journal.result(1,message(self.cmd,'STEP_RESULT',status='FAILED',output=None,error='late'))
        from helpers import result_ack
        self.receive(result_ack(self.cmd),kind='RESULT_ACK')
        self.reopen()
        self.receive()
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'],'ACKED')
        self.assertEqual(self.journal.get(1)['result'],row['result'])
        self.assertEqual(len(self.ros.requests),1)

    def test_durable_dispatch_intent_cannot_be_reused(self):
        self.receive()
        self.journal.mark_dispatch(1)
        with self.assertRaisesRegex(Rejected,'DISPATCH_INTENT_ALREADY_USED'):self.journal.mark_dispatch(1)
        self.journal.close()
        self.journal=Journal(self.config)
        self.assertEqual(self.journal.get(1)['state'],'IN_FLIGHT')

    def test_record_limit_preserves_dedupe_tombstones_and_refuses_new_work(self):
        self.journal.config=replace(self.config,max_records=1)
        self.receive()
        with self.assertRaisesRegex(Rejected,'JOURNAL_TOMBSTONE_LIMIT'):
            self.receive(command(self.clock,commandId=2,missionStepId=4))
        self.receive()  # Exact duplicate does not need new capacity.
        self.assertIsNotNone(self.journal.get(1))

    def test_state_byte_limit_fails_closed(self):
        self.journal.config=replace(self.config,max_state_bytes=1048576)
        (self.directory/'space').write_bytes(b'x'*1048576)
        with self.assertRaisesRegex(Rejected,'JOURNAL_CAPACITY'):self.receive()
        self.assertIsNone(self.journal.get(1))

    def test_unsafe_directory_modes_and_symlink_rejected(self):
        self.journal.close()
        self.directory.chmod(0o755)
        with self.assertRaisesRegex(Rejected,'UNSAFE_STATE_DIRECTORY'):Journal(self.config)
        self.directory.chmod(0o700)
        link=self.directory/'link'
        link.symlink_to(self.directory,target_is_directory=True)
        with self.assertRaisesRegex(Rejected,'UNSAFE_STATE_DIRECTORY'):Journal(replace(self.config,state_dir=str(link)))

    def test_symlink_journal_files_and_lock_rejected_without_touching_targets(self):
        self.journal.close()
        target=self.directory/'untouched'
        target.write_bytes(b'unchanged')
        target.chmod(0o600)
        for name in ('journal.sqlite3','journal.sqlite3-wal','journal.sqlite3-shm','instance.lock'):
            path=self.directory/name
            original=path.read_bytes() if path.exists() else None
            path.unlink(missing_ok=True)
            path.symlink_to(target)
            with self.subTest(name=name), self.assertRaises((Rejected,OSError)):Journal(self.config)
            self.assertEqual(target.read_bytes(),b'unchanged')
            path.unlink()
            if original is not None:
                path.write_bytes(original)
                path.chmod(0o600)

    def test_closed_or_failed_journal_never_creates_an_ack(self):
        self.journal.close()
        with self.assertRaises((AttributeError,sqlite3.Error)):self.receive()
        self.assertFalse(self.transport.publications)
