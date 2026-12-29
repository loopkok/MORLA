"""ROS-free composable runtime with fail-closed, monotonic command authority."""
import copy
import secrets
import threading
import time
import uuid

from .adapters import FakeAdapter, Ros2ControlFakeAdapter
from .resource_manager import ResourceManager


class RuntimeErrorCode(RuntimeError):
    pass


class RuntimeSession:
    def __init__(self, resolved, resource_root=None, clock=None, adapters=None, registry=None, allow_unverified_test_fixture=False, diagnostic_root=None, *, diagnostic_mode='full'):
        self.resolved = copy.deepcopy(resolved)
        self.clock = clock or time.monotonic_ns
        self.session_id = uuid.uuid4().hex
        self.status = 'VALIDATED'
        self.estop_latched = False
        self.epoch = 0
        self.lease = None
        self.sequence = {}
        self.operations = {}
        self.events = []
        self.lock = threading.RLock()
        self.command_guard = None  # Optional workstation arbiter; standalone callers retain their contract.
        self.resources = ResourceManager(resource_root)
        self.instances = {x['instance_id']: x for x in resolved.get('instances', [])}
        self.adapters = dict(adapters or {})
        self.max_age_ns = int(resolved.get('safety_policy', {}).get('max_sample_age_ns', 500_000_000))
        self._last_now = self.clock()
        self._event_callbacks = []
        self._command_callbacks = []
        self._operation_generation = 0
        self._pending_operation = None
        from .diagnostic_log import DiagnosticLog
        self.diagnostics = DiagnosticLog(self.session_id, self.resolved, root=diagnostic_root,
                                         clock=self.clock, default_mode=diagnostic_mode)
        self._last_diagnostic_inputs = {}

    def _now(self):
        now = self.clock()
        if now < self._last_now:
            self._revoke()
            self.status = 'FAULTED'
            raise RuntimeErrorCode('MONOTONIC_CLOCK_REGRESSION')
        self._last_now = now
        return now

    def _event(self, kind, **fields):
        event = {'event': kind, 'session_id': self.session_id, 'monotonic_ns': self.clock(), **fields}
        self.events.append(event)
        self.trace('event', event, monotonic_ns=event['monotonic_ns'])
        # Preserve a bounded in-memory ring; applications can persist event snapshots.
        if len(self.events) > 4096:
            del self.events[:1024]
        for callback in self._event_callbacks:
            try:
                callback(copy.deepcopy(event))
            except Exception:
                pass  # Observers never control device execution.
        return event

    def trace(self, kind, data, **context):
        """Optional diagnostics API for any adapter, controller or transport."""
        try: return self.diagnostics.emit(kind, data, **context)
        except Exception: return False  # Diagnostic observers never control motion.

    def trace_input(self, frame):
        source = getattr(frame, 'source_id', 'unknown')
        if not self.trace_enabled('input', component_id=source):
            return
        identity = (getattr(frame,'source_epoch',None), getattr(frame,'sequence',None), getattr(frame,'received_ns',None))
        if self._last_diagnostic_inputs.get(source) == identity: return
        if len(self._last_diagnostic_inputs) > 256: self._last_diagnostic_inputs.clear()
        self._last_diagnostic_inputs[source] = identity
        self.trace('input', {name:getattr(frame,name,None) for name in
                   ('source_id','source_epoch','sequence','received_ns','frame_id','valid','input_basis_id','ports','port_metadata')},
                   component_id=source)

    def trace_enabled(self, kind, **scope):
        return self.diagnostics.accepts(kind, **scope)

    def trace_feedback(self, component_id, sample):
        try: self.diagnostics.feedback(component_id, sample, now_ns=self.clock())
        except Exception: pass

    def on_event(self, callback):
        self._event_callbacks.append(callback)

    def on_command(self, callback):
        self._command_callbacks.append(callback)

    def renew(self, producer, token, ttl_ns=500_000_000):
        with self.lock:
            now = self._now()
            if self.lease and producer == self.lease['producer'] and token == self.lease['token']:
                if not isinstance(ttl_ns, int) or not 0 < ttl_ns <= 5_000_000_000:
                    ttl_ns = 500_000_000
                self.lease['expires_ns'] = now + ttl_ns
                return copy.deepcopy(self.lease)
            raise RuntimeErrorCode('NO_ACTIVE_AUTHORITY')

    def revoke(self, producer=None, resources=None, reason='producer_release'):
        with self.lock:
            # Releasing authority is a soft stop: the device stays enabled and
            # holds its last target, so the next activate does not re-enable a
            # gravity-sagged arm. Only estop/stop/reset cut motor power.
            errors = self._group_stop(reason, soft=True)
            if not errors:
                self.status = 'ESTOP_LATCHED' if self.estop_latched else 'READY_DISARMED'
            return self.state()

    disarm = revoke

    def estop(self, reason='operator_estop'):
        with self.lock:
            self._group_stop(reason)
            self.estop_latched = True
            self.status = 'ESTOP_LATCHED'
            return self.state()

    def reset(self, request_id):
        with self.lock:
            def action():
                errors = self._stop_adapters(self._actuators())
                self._revoke()
                self.estop_latched = False
                self.status = 'READY_DISARMED' if not errors else 'FAULTED'
                return {'reset': not errors, 'errors': errors}
            return self._operation(request_id, 'reset', action)

    def _revoke(self):
        self.epoch += 1
        self.lease = None
        self.sequence.clear()

    def _operation(self, request_id, action, callback):
        if not request_id or not isinstance(request_id, str):
            raise RuntimeErrorCode('REQUEST_ID_REQUIRED')
        if request_id in self.operations:
            old = self.operations[request_id]
            if old['action'] != action:
                raise RuntimeErrorCode('REQUEST_ID_REUSED')
            return copy.deepcopy(old)
        operation = {'request_id': request_id, 'action': action, 'status': 'RUNNING'}
        self.operations[request_id] = operation
        self._event('operation_started', request_id=request_id, action=action)
        try:
            operation['result'] = callback()
            operation['status'] = 'SUCCEEDED'
        except Exception as exc:
            operation.update(status='FAILED', error=str(exc))
            self._event('operation_failed', action=action, reason=str(exc))
        self._event('operation_finished', operation=operation)
        return copy.deepcopy(operation)

    def _actuators(self):
        return [key for key, value in self.instances.items() if value.get('kind') == 'actuator']

    def component_health(self, key, now=None):
        adapter = self.adapters[key]
        try:
            value = dict(adapter.health(self._now() if now is None else now))
        except Exception as exc:
            value = {'ready': False, 'sample_ns': 0, 'fault': True, 'reason': 'HEALTH_FAILED: ' + str(exc),
                     'source': 'unavailable', 'measured': False, 'synthetic': False}
        stamp = value.get('sample_ns')
        if type(stamp) is not int or stamp < 0:
            value.update(ready=False, fault=True, reason='INVALID_HEALTH_TIMESTAMP')
            stamp = 0
        # A feedback thread can publish a newer sample during adapter.health().
        age = self._now() - stamp
        value['age_ns'] = age
        value['fresh'] = 0 <= age <= self.max_age_ns
        value['ready'] = value.get('ready') is True and value['fresh']
        if age < 0:
            value.update(fault=True, reason='FUTURE_HEALTH_TIMESTAMP')
        return value

    def _health(self):
        now = self._now()
        result = {}
        for key in self.adapters:
            value = self.component_health(key, now)
            result[key] = value
            self.trace_feedback(key, value)
        return result

    def preflight(self):
        import importlib.util
        import shutil
        checks = []
        def module_missing(name):
            try:
                return importlib.util.find_spec(name) is None
            except (ModuleNotFoundError, ValueError):
                return True
        for key, instance in self.instances.items():
            backend, plugin = instance.get('backend', 'fake'), instance['plugin_id']
            missing = [name for name in instance.get('python_modules', []) if module_missing(name)]
            model = instance.get('geometry', {}).get('simulation') if backend == 'sim' else None
            provider = model.get('provider') if model else None
            if provider:
                from importlib import metadata
                entries = metadata.entry_points(group='morla.simulation_scenes')
                if sum(item.name == provider for item in entries) != 1:
                    missing.append('simulation_scene_provider:' + provider)
            elif model:
                from morla_core.plugins.models import simulation_model
                from morla_core.resource_locator import ResourceLookupError
                try:
                    simulation_model(instance)
                except (ResourceLookupError, KeyError, ValueError) as exc:
                    missing.append('simulation_model:' + str(exc))
            elif (backend == 'sim' and instance.get('kind') == 'actuator' and key not in self.adapters
                  and not instance.get('plugin_distribution')):
                from .plugins import adapter_entry
                try:
                    if adapter_entry(instance) is None:
                        missing.append('simulation_model_not_declared')
                except ValueError as exc:
                    missing.append(str(exc))
            if instance.get('plugin_distribution') and backend in {'real', 'fake', 'sim'}:
                from .plugins import adapter_entry
                try:
                    entry = adapter_entry(instance)
                except ValueError as exc:
                    missing.append(str(exc))
                    entry = None
                simulation = instance.get('geometry', {}).get('simulation') if backend == 'sim' else None
                if entry is None:
                    if not simulation:
                        missing.append('installed_adapter_entry_point:' + plugin + ':' + backend)
                    else:
                        if module_missing('mujoco'):
                            missing.append('mujoco')
                checks.append({'instance_id': key, 'backend': backend, 'backend_available': not missing,
                               'missing': missing, 'probe': 'installed_adapter_metadata_only_dependencies_unchecked',
                               'render_context_verified': None})
                continue
            if backend == 'sim':
                if module_missing('mujoco'): missing.append('mujoco')
                if (instance.get('kind') == 'sensor' and
                        instance.get('ports', {}).get('rgb', {}).get('semantic') == 'image'
                        and module_missing('PIL')):
                    missing.append('Pillow')
            elif backend == 'real' and plugin.startswith('morla.camera'):
                params = instance.get('parameters', {})
                kind = 'uvc' if plugin.endswith('.uvc') else 'ros_image' if plugin.endswith('.ros_image') else params.get('camera_backend')
                if kind == 'uvc':
                    if module_missing('cv2'): missing.append('opencv')
                    if not params.get('device_path', '').startswith('/dev/v4l/by-id/'): missing.append('stable_camera_device_path')
                elif kind == 'ros_image':
                    if module_missing('rclpy'): missing.append('rclpy')
                    if not params.get('compressed') and module_missing('PIL'): missing.append('Pillow')
                    if not params.get('image_topic'): missing.append('explicit_image_topic')
                else:
                    missing.append('camera_backend')
            elif backend == 'real' and instance.get('kind') == 'input':
                if module_missing('rclpy'): missing.append('rclpy')
                missing_probe = 'external_input_host_and_guarded_source_required'
                checks.append({'instance_id': key, 'backend': backend,
                               'backend_available': not missing, 'missing': missing,
                               'probe': missing_probe, 'render_context_verified': None})
                continue
            elif backend == 'real':
                # External adapters may use a direct TCP/serial SDK without ROS.
                # Inspect installed metadata only; preflight must not load device code.
                from importlib import metadata
                entries = metadata.entry_points(group='morla.adapters')
                selected = [entry for entry in entries if entry.name == plugin + ':real']
                if selected:
                    checks.append({'instance_id': key, 'backend': backend,
                                   'backend_available': len(selected) == 1 and not missing,
                                   'missing': missing + ([] if len(selected) == 1 else ['ambiguous_adapter_entry_point']),
                                   'probe': 'installed_adapter_metadata_only_dependencies_unchecked',
                                   'render_context_verified': None})
                    continue
                missing.append('installed_adapter_entry_point:'+plugin+':real')
            checks.append({'instance_id': key, 'backend': backend, 'backend_available': not missing, 'missing': missing,
                           'probe': 'metadata_only_no_hardware',
                           'render_context_verified': False if backend == 'sim' and plugin.startswith('morla.camera') else None})
        return {'components': checks, 'ready': all(item['backend_available'] for item in checks)}

    def start(self):
        with self.lock:
            if self.status != 'VALIDATED':
                raise RuntimeErrorCode('INVALID_START_STATE')
            self.status = 'PREPARING'
            self.diagnostics.start()
            try:
                keys = ['morla:active-system']
                for session in self.resolved.get('device_sessions', []):
                    keys.append(session.get('resource_key', session['session_id']))
                self.resources.acquire(keys)
                from .plugins import load_installed_adapter
                shared_devices = {}
                for key, instance in self.instances.items():
                    if key in self.adapters:
                        continue
                    context = {'session_id': self.session_id, 'clock': self.clock, 'instances': copy.deepcopy(self.instances),
                               'resource_root': str(self.resources.root), 'lane_fd': self.resources.lane_fd,
                               'diagnostics': self.trace, 'trace_feedback': self.trace_feedback,
                               'shared_device_sessions': shared_devices,
                               'device_session': next((copy.deepcopy(device) for device in self.resolved.get('device_sessions', [])
                                                       if key in device.get('instances', [])), None)}
                    adapter = load_installed_adapter(copy.deepcopy(instance), context)
                    if adapter is not None:
                        self.adapters[key] = adapter
                if any(row.get('backend') == 'sim' and key not in self.adapters
                       for key, row in self.instances.items()):
                    from .sim_mujoco import make_sim_adapters
                    for key, adapter in make_sim_adapters(self).items():
                        self.adapters.setdefault(key, adapter)
                if any(row.get('backend') == 'real' for row in self.instances.values()):
                    from .cameras import make_camera_adapters
                    candidates = make_camera_adapters(self)
                    for key, adapter in candidates.items():
                        self.adapters.setdefault(key, adapter)
                for key, instance in self.instances.items():
                    if key not in self.adapters:
                        if instance.get('backend', 'fake') != 'fake':
                            raise RuntimeErrorCode('BACKEND_UNAVAILABLE: ' + key)
                        factory = Ros2ControlFakeAdapter if instance['plugin_id'] == 'morla.ros2_control.mock' else FakeAdapter
                        self.adapters[key] = factory(instance)
                    self.adapters[key].configure({'session_id': self.session_id, 'instance': copy.deepcopy(instance),
                                                  'diagnostics': self.trace, 'trace_feedback': self.trace_feedback})
                self.status = 'READY_DISARMED'
                self._event('ready_disarmed')
            except Exception as exc:
                self._revoke()
                self._cleanup()
                self.status = 'FAULTED'
                self.trace('start_failed', {'status':self.status,'reason':str(exc)})
                self.diagnostics.close({'status':self.status,'reason':'start_failed'})
                raise
            return self.state()

    def _managed_operation(self, name, request_id, component_ids=None):
        targets = list(component_ids) if component_ids is not None else self._actuators()
        if (not targets and name not in ('prepare', 'activate')) or len(targets) != len(set(targets)) or not set(targets) <= set(self._actuators()):
            raise RuntimeErrorCode('INVALID_OPERATION_RESOURCES')
        signature = (name, tuple(targets))
        with self.lock:
            if not isinstance(request_id, str) or not request_id:
                raise RuntimeErrorCode('REQUEST_ID_REQUIRED')
            old = self.operations.get(request_id)
            if old is not None:
                if old.get('signature') != signature:
                    raise RuntimeErrorCode('REQUEST_ID_REUSED')
                return copy.deepcopy(old)
            if self._pending_operation is not None:
                raise RuntimeErrorCode('OPERATION_BUSY')
            generation = self._operation_generation
            operation = {'request_id': request_id, 'action': name, 'signature': signature, 'status': 'RUNNING'}
            self.operations[request_id] = operation
            self._pending_operation = request_id
            self._event('operation_started', request_id=request_id, action=name, component_ids=targets)

        def check_generation():
            with self.lock:
                if generation != self._operation_generation or self.status in ('STOPPING', 'STOPPED', 'FAULTED', 'ESTOP_LATCHED'):
                    raise RuntimeErrorCode('OPERATION_CANCELLED')

        def execute():
            completed = []
            dispatch_only = []
            try:
                for key in targets:
                    check_generation()
                    adapter = self.adapters[key]
                    if name == 'activate':
                        result = adapter.activate()
                    elif name == 'prepare':
                        result = adapter.prepare()
                    else:
                        result = adapter.operate(name)
                    if result is False:
                        raise RuntimeErrorCode('OPERATION_FAILED: ' + key)
                    if isinstance(result, dict) and result.get('completed') is False:
                        dispatch_only.append({'component_id': key, **result})
                    else:
                        completed.append(key)
                    check_generation()
                with self.lock:
                    check_generation()
                    if name == 'activate':
                        self.status = 'ACTIVE'
                        self._event('activated')
                    elif self.status != 'ACTIVE':
                        self.status = 'READY_DISARMED'
                    operation.update(status='DISPATCHED' if dispatch_only else 'SUCCEEDED',
                                     result={'completed': completed, 'pending_confirmation': dispatch_only})
            except Exception as exc:
                # Compensate even a late enable reply after cancellation. Do not
                # hold the control-plane lock while waiting on native services.
                errors = self._stop_adapters(targets)
                with self.lock:
                    self._revoke()
                    if generation == self._operation_generation:
                        self.status = 'FAULTED'
                    operation.update(status='CANCELLED' if str(exc) == 'OPERATION_CANCELLED' else 'FAILED',
                                     error=str(exc), stop_failures=errors, completed=completed)
                    self._event('operation_failed', action=name, reason=str(exc), stop_failures=errors)
            finally:
                with self.lock:
                    if self._pending_operation == request_id:
                        self._pending_operation = None
                    self._event('operation_finished', operation=operation)
        asynchronous = any(self.instances[key].get('backend', 'fake') != 'fake' for key in targets)
        if asynchronous:
            threading.Thread(target=execute, name='morla-operation-' + name, daemon=True).start()
        else:
            execute()
        with self.lock:
            return copy.deepcopy(operation)

    def prepare(self, request_id, component_ids=None):
        return self._managed_operation('prepare', request_id, component_ids)

    def activate(self, request_id, component_ids=None):
        return self._managed_operation('activate', request_id, component_ids)

    def operation(self, request_id):
        with self.lock:
            return copy.deepcopy(self.operations[request_id])

    def cancel_operation(self, request_id):
        with self.lock:
            operation = self.operations[request_id]
            if operation['status'] not in ('RUNNING', 'DISPATCHED', 'CANCEL_REQUESTED'):
                return copy.deepcopy(operation)
            errors = self._group_stop('operation_cancelled')
            if not errors:
                self.status = 'READY_DISARMED'
            if operation['status'] in ('RUNNING', 'CANCEL_REQUESTED'):
                operation['status'] = 'CANCEL_REQUESTED'
            else:
                operation['status'] = 'CANCELLED'
            operation['stop_failures'] = errors
            return copy.deepcopy(operation)

    def acquire(self, producer, resources=None, ttl_ns=500_000_000, request_id=None):
        with self.lock:
            if self.estop_latched:
                raise RuntimeErrorCode('RESET_REQUIRED')
            now = self._now()
            selected = list(resources) if resources is not None else self._actuators()
            if not selected or len(selected) != len(set(selected)) or not set(selected) <= set(self._actuators()):
                raise RuntimeErrorCode('INVALID_RESOURCES')
            if not isinstance(producer, str) or not producer:
                raise RuntimeErrorCode('INVALID_LEASE')
            if not isinstance(ttl_ns, int) or not 0 < ttl_ns <= 5_000_000_000:
                ttl_ns = 500_000_000
            self._revoke()
            self.lease = {'session_id': self.session_id, 'producer': producer, 'resources': selected,
                          'epoch': self.epoch, 'token': secrets.token_hex(24), 'expires_ns': now + ttl_ns}
            self._event('authority_granted', producer=producer, resources=selected, epoch=self.epoch)
            return copy.deepcopy(self.lease)

    def switch(self, producer, resources=None, input_received_ns=None, ttl_ns=500_000_000, request_id=None):
        with self.lock:
            if self.estop_latched:
                raise RuntimeErrorCode('RESET_REQUIRED')
            self._revoke()
            # All old output is stopped before any grant. The handover keeps
            # the devices enabled: immediately re-activating a powered-down
            # arm would re-enable it from a gravity-sagged pose.
            errors = self._group_stop('authority_switch', soft=True)
            if errors:
                raise RuntimeErrorCode('STOP_ACK_MISSING')
            try:
                for key in self._actuators():
                    if self.adapters[key].activate() is False:
                        raise RuntimeErrorCode('REANCHOR_FAILED: ' + key)
            except Exception:
                self._group_stop('reanchor_failed')
                raise
            self.status = 'ACTIVE'
            return self.acquire(producer, resources, ttl_ns, request_id)

    def submit(self, command):
        with self.lock:
            dispatched = []
            attempted = False
            self.trace('command_request', command)
            adapter_receipts = {}
            try:
                now = self._now()
                if self.estop_latched:
                    raise RuntimeErrorCode('RESET_REQUIRED')
                if self.command_guard is not None:self.command_guard(command)
                seq = command.get('sequence', 0)
                commands = command.get('commands', [])
                ids = [x['component_id'] for x in commands]
                if not ids or len(ids) != len(set(ids)) or not set(ids) <= set(self._actuators()):
                    raise RuntimeErrorCode('COMMAND_RESOURCES')
                for item in commands:
                    attempted = True
                    result = self.adapters[item['component_id']].submit(copy.deepcopy(item))
                    adapter_receipts[item['component_id']] = result
                    if result is False or isinstance(result, dict) and not result.get('accepted', True):
                        raise RuntimeErrorCode('DISPATCH_FAILED: ' + item['component_id'])
                    dispatched.append(item['component_id'])
                receipt = {'accepted': True, 'sequence': seq, 'dispatched': dispatched, 'monotonic_ns': now}
                self._event('command_dispatched', sequence=seq, components=dispatched)
                if self.trace_enabled('command_receipt'):
                    self.trace('command_receipt', {'receipt':receipt,'adapter_receipts':adapter_receipts,
                                                 'execution_acknowledgement':'see_adapter_receipts_not_implied_by_dispatch'})
                for callback in self._command_callbacks:
                    try:
                        callback(copy.deepcopy(command), copy.deepcopy(receipt))
                    except Exception as exc:
                        self._event('observer_failed', reason=str(exc))
                return receipt
            except Exception as exc:
                if attempted:
                    self._group_stop('partial_dispatch')
                self._event('command_rejected', reason=str(exc), dispatched=dispatched)
                if self.diagnostics.options['mode'] == 'full':
                    self.trace('command_receipt', {'accepted':False,'reason':str(exc),'dispatched':dispatched,
                                                 'adapter_receipts':adapter_receipts})
                return {'accepted': False, 'reason': str(exc), 'dispatched': dispatched}

    def tick(self):
        with self.lock:
            self._now()
            return self.state()

    def _stop_adapters(self, targets, timeout_s=1.0, soft=False):
        # Independent devices stop concurrently. A hanging injected adapter cannot
        # hold the control plane forever. Real SDK state remains in owned child
        # processes and must have its separately verified board watchdog.
        # A soft stop releases output without powering the device down; adapters
        # without a release() keep the hard stop.
        jobs, errors = [], []
        grouped = {}
        for key in targets:
            adapter = self.adapters[key]
            physical = id(adapter.session) if getattr(adapter, 'device_scoped_stop', False) else id(adapter)
            grouped.setdefault(physical, []).append(key)
        for keys in grouped.values():
            group_adapter = self.adapters[keys[0]]
            done, outcome = threading.Event(), {}
            def stop_one(keys=keys, done=done, outcome=outcome):
                try:
                    adapter = self.adapters[keys[0]]
                    stops = getattr(adapter, 'release', None) if soft else None
                    if (stops or adapter.stop)() is False:
                        raise RuntimeErrorCode('STOP_ACK_MISSING')
                    outcome['ok'] = True
                except Exception as exc:
                    outcome['error'] = str(exc)
                finally:
                    done.set()
            started = time.monotonic()
            threading.Thread(target=stop_one, name='morla-stop-' + keys[0], daemon=True).start()
            # Adapters whose stop RPC is slower than the default may declare
            # the wait they need; other adapters keep the shared 1 s budget.
            try:
                wait_s = float(getattr(group_adapter, 'stop_wait_s', timeout_s))
            except Exception:
                wait_s = timeout_s
            jobs.append((keys, done, outcome, started + max(timeout_s, wait_s)))
        for keys, done, outcome, deadline in jobs:
            if not done.wait(max(0.0, deadline - time.monotonic())):
                errors.append({'component': keys[0], 'reason': 'STOP_TIMEOUT'})
            elif not outcome.get('ok'):
                errors.append({'component': keys[0], 'reason': outcome.get('error', 'STOP_FAILED')})
            else:
                for key in keys:
                    if hasattr(self.adapters[key], 'active'):
                        self.adapters[key].active = False
        return errors

    def _group_stop(self, reason, soft=False):
        self._operation_generation += 1
        self._revoke()
        errors = self._stop_adapters(self._actuators(), soft=soft)
        self.status = 'FAULTED' if errors or reason not in ('lease_expired',) else 'READY_DISARMED'
        self._event('group_stopped', reason=reason, errors=errors)
        return errors

    def _cleanup(self):
        available = [key for key in self._actuators() if key in self.adapters]
        errors = self._stop_adapters(available)
        jobs = []
        grouped = {}
        for key, adapter in self.adapters.items():
            grouped.setdefault(id(getattr(adapter, 'session', adapter)), (key, adapter))
        for key, adapter in reversed(list(grouped.values())):
            done, outcome = threading.Event(), {}
            def close_one(adapter=adapter, done=done, outcome=outcome):
                try:
                    if adapter.close() is False:
                        raise RuntimeErrorCode('CLOSE_FAILED')
                    outcome['ok'] = True
                except Exception as exc:
                    outcome['error'] = str(exc)
                finally:
                    done.set()
            threading.Thread(target=close_one, name='morla-close-' + key, daemon=True).start()
            jobs.append((key, done, outcome))
        deadline = time.monotonic() + 3.0
        close_uncertain = False
        for key, done, outcome in jobs:
            if not done.wait(max(0, deadline - time.monotonic())) or not outcome.get('ok'):
                close_uncertain = True
                failure = {'component': key, 'reason': outcome.get('error', 'CLOSE_TIMEOUT')}
                errors.append(failure)
                self._event('close_failed', **failure)
        # Unknown cleanup cannot free the host lane for a second device owner.
        # Owned children also retain the inherited lock until they actually exit.
        if not close_uncertain:
            self.resources.release()
        return errors

    def stop(self, request_id=None):
        with self.lock:
            def action():
                self.status = 'STOPPING'
                errors = self._group_stop('operator_stop')
                errors.extend(self._cleanup())
                self.status = 'FAULTED' if errors else 'STOPPED'
                return {'errors': errors}
            result = self._operation(request_id or uuid.uuid4().hex, 'stop', action)
        self.diagnostics.close({'status':self.status,'operation':result,'pending_operation':self._pending_operation,
                                'operations':list(self.operations.values())})
        return result

    def invoke(self, operation, request_id, component_ids=None):
        if operation == 'status':
            return self.operation(request_id)
        if operation == 'cancel':
            return self.cancel_operation(request_id)
        if operation in ('home', 'workpos', 'disable'):
            return self._managed_operation(operation, request_id, component_ids)
        if operation == 'reset':
            return self.reset(request_id)
        if operation == 'estop':
            return self.estop()
        if operation == 'prepare':
            return self.prepare(request_id, component_ids)
        if operation == 'activate':
            return self.activate(request_id, component_ids)
        if operation == 'disarm':
            return self._operation(request_id,'disarm',lambda:self.revoke(reason='operator_disarm'))
        if operation == 'stop':
            return self.stop(request_id)
        raise RuntimeErrorCode('UNSUPPORTED_OPERATION')

    def state(self):
        with self.lock:
            return {'session_id': self.session_id, 'status': self.status, 'state': self.status,
                'epoch': self.epoch, 'authority': None if not self.lease else {
                    k: v for k, v in self.lease.items() if k != 'token'},
                'components': self._health() if self.status not in ('STOPPED', 'FAULTED', 'ESTOP_LATCHED') else {},
                'diagnostic_log': self.diagnostics.status(),
                'events': copy.deepcopy(self.events[-100:]), 'operations': copy.deepcopy(list(self.operations.values()))}
