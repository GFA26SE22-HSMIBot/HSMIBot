"""Face-triggered local capture with durable, idempotent Backend registration.

The caller supplies the exact JPEG analyzed by AI. No camera is called during
recovery; a missing file after an intent remains uncertain for operator review.
The runtime must hold StorageRootLock for this store/journal throughout.
"""

import time
import uuid

from robot_agent.media.media_upload_worker import MediaUploadWorker


class FaceCapture:
    def __init__(self, api, journal, store, uploader, cooldown=60, clock=time.time):
        if cooldown < 1:
            raise ValueError('Positive cooldown required')
        self.api, self.journal, self.store = api, journal, store
        self.clock, self.cooldown = clock, cooldown
        self.upload = MediaUploadWorker(api, journal, store, uploader)
        with journal.db:
            journal.db.execute('CREATE TABLE IF NOT EXISTS face_events '
                               '(id TEXT PRIMARY KEY, state TEXT, created REAL, faces INTEGER)')
        self.hits = self.absent = 0
        # On restart, require absence before admitting another face encounter.
        self.armed = not bool(self.events())

    def events(self):
        return list(self.journal.db.execute('SELECT id,state,created,faces FROM face_events ORDER BY created,id'))

    def _state(self, identity, state):
        with self.journal.db:
            self.journal.db.execute('UPDATE face_events SET state=? WHERE id=?', (state, identity))

    def observe(self, jpeg, face_count):
        if type(face_count) is not int or face_count < 0:
            raise ValueError('Invalid detection count')
        if not face_count:
            self.hits = 0
            self.absent += 1
            if self.absent >= 5:
                self.armed = True
            return None
        self.absent = 0
        self.hits += 1
        events = self.events()
        if (not self.armed or self.hits < 2 or any(e[1] != 'DONE' for e in events)
                or (events and self.clock() - events[-1][2] < self.cooldown)
                or self.store.free_fraction() < 0.10):
            return None
        identity = str(uuid.uuid4())
        # This intent survives a crash before/after rename or an HTTP response loss.
        with self.journal.db:
            self.journal.db.execute('INSERT INTO face_events VALUES (?,?,?,?)',
                                   (identity, 'INTENT', self.clock(), face_count))
        self.armed = False
        self.store.publish(identity, jpeg)
        self._state(identity, 'STORED')
        return identity

    def pump(self):
        """Replay the same UUID/bytes; never recapture or abandon an unclear outcome."""
        for identity, state, created, faces in self.events():
            if state in ('DONE', 'UNCERTAIN'):
                continue
            try:
                manifest = self.store.inspect(identity)
            except (OSError, ValueError):
                self._state(identity, 'UNCERTAIN')
                continue
            if state == 'INTENT':
                self._state(identity, 'STORED')
            job = self.journal.get(identity)
            if job is None:
                remote = self.api.create(identity)
                if remote.get('localManifest') and remote['localManifest'] != manifest:
                    raise ValueError('Remote/local manifest mismatch')
                job = self.journal.accept(remote)
            if job['capture_state'] != 'LOCAL_READY':
                remote = self.api.claim(identity)
                self.journal.accept(remote)
                if remote.get('localManifest') and remote['localManifest'] != manifest:
                    raise ValueError('Remote/local manifest mismatch')
                self.journal.update(identity, claim_token=remote['claimToken'],
                                    capture_state='LOCAL_READY', manifest=manifest,
                                    local_ready_at=created, ai_state='COMPLETED',
                                    ai_result={'processor': 'face-ai-local', 'face_count': faces},
                                    ai_finished_at=created)
            self.upload.run(identity)
            if self.journal.get(identity)['upload_state'] == 'AVAILABLE':
                self._state(identity, 'DONE')
