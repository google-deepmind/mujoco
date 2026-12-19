# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Opt-in hot reloading of plugin modules.

Hot reloading is off by default. ``enable()`` turns it on for the whole process
(the launchers and viewer call it with ``ViewerConfig.hot_reload``, i.e.
``--hot_reload``, which says what to reload: ``all``, ``plugins``, ``model``,
or the class names of the plugins to reload; see ``Options.parse``). The viewer
loop calls ``tick()`` once per frame and ``ViewerHandle.sync`` calls it once
per step.
When a watched ``.py`` file is saved, ``tick()`` does the following:

1. Reloads the changed module and every watched module that imports it,
   dependencies first.
2. Swaps the class of each affected plugin in place (``plugin.__class__ =
   new_cls``). The instance, its state, and references to it held elsewhere are
   all kept.
3. Rebuilds the registry's handler table and dispatches
   ``HotReloadEvent(plugins=...)`` with the affected plugins.

Studio reports a watched handler's first failure until its module reloads.
Model retries also report changed errors. GUI errors unwind the ImGui frame.
Exceptions in other plugins propagate normally.

Watched modules are the modules of the registry's plugins plus the ``.py``
modules they import from their own directory. A plugin can also list external
modules or their names in ``watched_modules``. When one reloads, the plugin
receives the event even if its class did not change. Built-in plugins such as
``studio_app.App``, ``StepControl``, and ``SimHistory`` are regular
plugins and are hot-reloaded like any other plugin. Framework modules (the
modules of the registry's host and what they import, ``messages``, ``plugin``,
``plugin_registry``, ``hot_reload_utils``, and this module) are never reloaded;
editing one logs "restart required" (later, when manual restart prompting is
wired into WebViewer, this will also surface a restart button there). Plugins
defined in ``__main__`` (the script being run) cannot be reloaded.

Design goal: a hard boundary between reloadable and fixed code:

- **Reloadable:**
  - The modules of registered plugins (both user plugins and built-in plugins
    such as ``studio_app.App``, ``StepControl``, and ``SimHistory``)
    and their local imports (here).
  - The shown model file with its includes and assets (``ViewerHandle``, via
    ``watch_files``). A sim plugin that builds a model in Python can handle
    ``HotReloadEvent`` and call ``self.handle.reload()`` so its model is
    rebuilt when that plugin is reloaded.
- **Fixed:**
  - The framework modules above (``messages``, ``plugin``, ``plugin_registry``,
    ``hot_reload_utils``, ``hot_reload``, and the host viewer/handle modules
    plus their local imports).
  - The C++ binary and ``__main__``.
  - The *set of registered plugin instances*: ``PluginRegistry`` has no late
    registration, ``register`` scans a registry's plugins once, and a reload
    swaps the class of an existing instance but never creates or registers one.

Keeping the fixed side solid is what makes reloading safe: the reloader only
reasons about code behind instances it already knows, and a bad save can only
break that plugin, never the loop. In practice, the minimal live-coding hook is
one registered viewer plugin and one registered sim plugin whose module you
own; those can grow into anything (new handlers are discovered on the swap),
while adding another instance needs a restart. When adding custom behavior,
prefer registering small separate plugins next to ``studio_app.App`` or
``StepControl`` over subclassing them: handlers are discovered by method name,
so a subclass can accidentally shadow a base-class handler.

State across reloads and ``HotReloadEvent``:

- Declare default attribute values on the class (e.g. ``height: int = 5``).
  Attributes already mutated in ``self.__dict__`` keep their live values across
  reloads (unless the class attribute's default literal in the source file
  changed, in which case the new default takes effect), while any newly added
  class attribute is immediately visible on the existing instance without
  re-running ``__init__``.
- Dispatched ``HotReloadEvent(plugins=...)`` notifications give plugins an
  explicit hook to reconcile state after a live code swap, so any invariant or
  data-shape change introduced while editing can be handled cleanly without
  restarting. Common uses when ``self in event.plugins``:
  - Initialize newly added mutable attributes (buffers, queues, dicts) that
    would normally be created in ``__init__``.
  - Recompute or invalidate cached/derived state (e.g. lookup tables, or cached
    MuJoCo body/joint/geom IDs after changing which names the plugin queries).
  - Migrate or reset live state whose schema or shape changed (e.g. resizing a
    ring buffer or history array, resetting a state machine whose states
    changed, or clearing stale plot series).
  - Trigger an immediate side effect so the edit is visible right away (e.g.
    rebuilding and publishing a procedural ``MjSpec`` scene, or re-sending a UI
    state snapshot).

Every reload, failed reload and edit that needs a restart is also dispatched to
all plugins as a ``messages.ReloadStatusEvent``.
"""

from collections.abc import Iterable
import dataclasses
import logging
import sys
import threading
import time
import traceback
import types
from typing import Any
import weakref

from mujoco.studio import hot_reload_utils as utils
from mujoco.studio import messages
from mujoco.studio import plugin_registry

FileWatcher = utils.FileWatcher

_HOT_RELOAD_POLL_INTERVAL_S = 0.25


logger = logging.getLogger(__name__)
# INFO is always enabled so status records reach the Studio Console even when
# the root logger is left at its default WARNING level.
logger.setLevel(logging.INFO)


def _log(text: str, level: int = logging.INFO) -> None:
  logger.log(level, '[Studio hot reload] %s', text)


@dataclasses.dataclass(frozen=True)
class Options:
  """What hot reloading covers; ``parse()`` reads it from ``--hot_reload``.

  Attributes:
    model: Whether the shown model file (with its includes and assets) is
      reloaded when saved.
    plugins: Which registered plugins are reloaded when their module is saved:
      all of them (True), none (False), or those whose class has one of the
      given names.
  """

  model: bool = True
  plugins: bool | frozenset[str] = True

  @classmethod
  def parse(cls, text: str) -> 'Options':
    """Parses a ``--hot_reload`` value.

    ``all`` covers plugins and the model, ``plugins`` and ``model`` one of the
    two, and anything else names a plugin class to reload, e.g.
    ``MySimPlugin,MyViewerPlugin,...``. Items combine with commas
    (``model,MySimPlugin``).

    Args:
      text: The flag value; empty for nothing.

    Raises:
      ValueError: If an item is neither a keyword nor a valid class name.
    """
    model = all_plugins = False
    names: set[str] = set()
    for item in text.split(','):
      item = item.strip()
      if item == 'all':
        model = all_plugins = True
      elif item == 'plugins':
        all_plugins = True
      elif item == 'model':
        model = True
      elif item.isidentifier():
        names.add(item)
      elif item:
        raise ValueError(
            f'--hot_reload item {item!r} is not all, plugins, model, or a'
            ' plugin class name.'
        )
    return cls(model=model, plugins=all_plugins or frozenset(names) or False)

  def reloads(self, plugin: Any) -> bool:
    """Returns whether ``plugin`` is reloaded when its module is saved."""
    if isinstance(self.plugins, bool):
      return self.plugins
    return type(plugin).__name__ in self.plugins


@dataclasses.dataclass
class _Failure:
  """Keep reporting the failure until the affected callback succeeds."""

  event: messages.ReloadStatusEvent
  retry: bool = False


@dataclasses.dataclass
class _RegistryState:
  """Per-registry bookkeeping (must not strongly reference host or registry)."""

  seen_generation: int
  # Instance ID -> defining module. Do not keep plugin instances alive.
  isolated: dict[int, str] = dataclasses.field(default_factory=dict)
  # Plugin ID -> external module names, refreshed after HotReloadEvent.
  external: dict[int, set[str]] = dataclasses.field(default_factory=dict)
  # Unwatched exceptions caught during the outermost watched call.
  escaping: list[Exception] | None = None
  # Both endpoints publish under the reloader lock. Only the owner drains.
  pending: list[messages.ReloadStatusEvent] = dataclasses.field(
      default_factory=list
  )
  # One event per instance and handler, also replayed to late listeners.
  failures: dict[tuple[int, str], _Failure] = dataclasses.field(
      default_factory=dict
  )


class Reloader:
  """Watches plugin modules and hot-reloads them into plugin registries.

  One instance serves every registry in the process, since modules are shared.
  Each registry is updated only from its own ``tick()`` call, i.e. on its own
  thread and between frames or steps.
  """

  def __init__(
      self,
      options: Options = Options(),
      poll_interval: float = _HOT_RELOAD_POLL_INTERVAL_S,
  ) -> None:
    self._options = options
    self._poll_interval = poll_interval
    self._next_poll = 0.0
    self._lock = threading.Lock()
    self._files = FileWatcher()
    # A file can be imported under several names (e.g. `helper` and
    # `studio_plugins.helper`); a change must reload all of them.
    self._path_to_modules: dict[str, set[str]] = {}
    # Reloadable modules -> the reloadable modules they import.
    self._deps: dict[str, set[str]] = {}
    self._pinned: set[str] = set()
    self._failed: set[str] = set()
    # Reloadable modules -> the generation that last reloaded them.
    self._reloaded_in: dict[str, int] = {}
    self._warned: set[str] = set()
    self._registries: weakref.WeakKeyDictionary[Any, _RegistryState] = (
        weakref.WeakKeyDictionary()
    )
    self.generation = 0

  @property
  def options(self) -> Options:
    """What this reloader covers."""
    return self._options

  @property
  def watched_modules(self) -> set[str]:
    """Names of the modules that are reloaded when their source changes."""
    return set(self._deps)

  @property
  def poll_interval(self) -> float:
    """Minimum seconds between two checks of the watched files."""
    return self._poll_interval

  def tick(self, registry: plugin_registry.PluginRegistry, host: Any) -> None:
    """Reloads changed modules and updates ``registry``'s plugins.

    Args:
      registry: The registry to update.
      host: The object that owns ``registry`` (a Viewer or ViewerHandle). Its
        modules are framework code and are never reloaded.
    """
    state = self._registries.get(registry)
    if state is None:
      self.register(registry, host)
      state = self._registries[registry]

    # Another thread may be reloading or swapping; skip the lock so this
    # thread's frame or step loop never stalls. It will pick up the new
    # classes and statuses on its next tick.
    if not self._lock.acquire(blocking=False):
      return
    try:
      now = time.monotonic()
      if now >= self._next_poll:
        self._next_poll = now + self._poll_interval
        self._reload_changed()
      affected = []
      if state.seen_generation != self.generation:
        affected = self._update_plugins(registry, state)
      statuses, state.pending = state.pending, []
    finally:
      self._lock.release()

    # Dispatch outside the lock so plugin handlers do not hold it.
    if affected:
      registry.dispatch(messages.HotReloadEvent(plugins=tuple(affected)))
      self._refresh_watches(registry, state)
    for status in statuses:
      registry.dispatch(status)

  def _report(
      self,
      name: str,
      status: messages.ReloadStatus,
      details: str = '',
      *,
      handler: str = '',
  ) -> messages.ReloadStatusEvent:
    """Queues a status for every registry's next ``tick()`` (lock held)."""
    event = messages.ReloadStatusEvent(name, status, details, handler=handler)
    # Both endpoints read their own queue directly, which relies on sharing a
    # process; a multi-process launcher would send statuses over the channel
    # instead, as ViewerHandle does for the model.
    for state in self._registries.values():
      if status is messages.ReloadStatus.OK and not handler:
        for key in list(state.failures):
          if state.failures[key].event.name == name:
            del state.failures[key]
      state.pending.append(event)
    return event

  def _report_handler(
      self,
      state: _RegistryState,
      key: tuple[int, str],
      module: str,
      handler: str,
      status: messages.ReloadStatus,
      details: str = '',
  ) -> None:
    """Reports a handler failure or recovery unless its code was replaced."""
    with self._lock:
      if self._reloaded_in.get(module, 0) > state.seen_generation or (
          status is messages.ReloadStatus.FAILED
          and any(
              self._reloaded_in.get(name, 0) > state.seen_generation
              for name in state.external.get(key[0], ())
          )
      ):
        # The other thread already reloaded newer code for this handler.
        # External reloads do not clear failures keyed under `module`, so OK
        # recoveries are only skipped when `module` itself reloaded.
        return
      event = self._report(module, status, details, handler=handler)
      if status is messages.ReloadStatus.FAILED:
        state.failures[key] = _Failure(event)
      else:
        assert status is messages.ReloadStatus.OK, f'Unexpected: {status!r}'
        state.failures.pop(key, None)
    if status is messages.ReloadStatus.FAILED:
      _log(
          f'{handler} raised (repeats hidden until the next reload):\n'
          + details,
          logging.ERROR,
      )

  def _install_guards(
      self, registry: plugin_registry.PluginRegistry, state: _RegistryState
  ) -> None:
    """Installs or removes exception wrappers for ``state.isolated``."""
    if state.isolated:
      registry.rebuild_handlers(
          wrap=lambda p, fn: self._wrap(state, p, fn),
          wrap_callback=lambda p, fn, name: self._wrap(state, p, fn, gui=name),
          owner=self,
      )
    elif isinstance(registry.wrapper_owner, Reloader):
      registry.rebuild_handlers()

  # -- Watch set ---------------------------------------------------------------

  def register(
      self, registry: plugin_registry.PluginRegistry, host: Any
  ) -> None:
    """Watches and isolates eligible plugins before the first dispatch."""
    with self._lock:
      if registry in self._registries:
        return
      for module in (
          sys.modules[__name__],
          utils,
          messages,
          plugin_registry,
      ):
        self._pin(module)
      # The host class and its bases from the same directory (e.g. WebViewer
      # and Viewer) are framework code.
      host_dir = utils.module_dir(type(host).__module__)
      for cls in type(host).__mro__:
        module = sys.modules.get(cls.__module__)
        if module is not None and utils.module_dir(cls.__module__) == host_dir:
          self._pin(module)

      state = _RegistryState(seen_generation=0)
      for plugin in registry.plugins:
        if plugin is host or not self._options.reloads(plugin):
          continue
        cls = type(plugin)
        if cls.__module__ == '__main__':
          self._warn_once(
              utils.class_name(cls),
              f'{cls.__qualname__} is defined in the script being run'
              ' (__main__); move it into a module to hot-reload it.',
          )
          continue
        module = sys.modules.get(cls.__module__)
        if module is not None:
          self._watch(module)
        # Skip classes that cannot be looked up by name on reload (such as
        # classes defined inside a function). Record the set once so a later
        # failed swap keeps protecting the old instance.
        if cls.__module__ in self._deps:
          if utils.current_class(cls) is not None:
            state.isolated[id(plugin)] = cls.__module__
        elif cls.__module__ not in self._pinned:
          self._warn_once(
              utils.class_name(cls),
              f'Cannot hot-reload {cls.__qualname__}: module'
              f' {cls.__module__!r} has no .py source file.',
          )

      for other in self._registries.values():
        state.pending.extend(f.event for f in other.failures.values())
      self._registries[registry] = state
      # A peer may have reloaded a shared module since plugin construction.
      self._update_plugins(registry, state, initial=True)
    self._refresh_watches(registry, state)
    with self._lock:
      watched = sorted(self._deps)
    _log('Watching ' + (', '.join(watched) or 'nothing'))

  def _refresh_watches(
      self, registry: plugin_registry.PluginRegistry, state: _RegistryState
  ) -> None:
    """Reads plugin properties outside the lock, then updates the graph."""
    external = state.external.copy()
    for plugin in registry.plugins:
      if id(plugin) not in state.isolated:
        continue
      key = (id(plugin), 'watched_modules')
      cls = type(plugin)
      label = f'{cls.__qualname__}.watched_modules'
      try:
        items = getattr(plugin, 'watched_modules', ())
        if isinstance(items, str):
          items = (items,)
        names = {
            item if isinstance(item, str) else item.__name__ for item in items
        }
      except Exception:  # pylint: disable=broad-exception-caught
        # Keep the last working watch list so a save can fix the property.
        previous = state.failures.get(key)
        if previous is None or previous.retry:
          self._report_handler(
              state,
              key,
              cls.__module__,
              label,
              messages.ReloadStatus.FAILED,
              traceback.format_exc().rstrip('\n'),
          )
        continue
      if key in state.failures:
        self._report_handler(
            state, key, cls.__module__, label, messages.ReloadStatus.OK
        )
      if names:
        external[id(plugin)] = names
      else:
        external.pop(id(plugin), None)

    with self._lock:
      if not external and not state.external:
        return
      state.external = external
      for names in external.values():
        for name in names:
          module = sys.modules.get(name)
          if module is not None:
            self._watch(module)

      # Relink imports across directories after all roots are known.
      for name in list(self._deps):
        module = sys.modules.get(name)
        if module is not None:
          self._update_deps(module)
      self._prune_watches()

  def _prune_watches(self) -> None:
    """Drops modules no longer reachable from any registry (lock held)."""
    pending = []
    for state in self._registries.values():
      pending.extend(state.isolated.values())
      for names in state.external.values():
        pending.extend(names)
    active = set()
    while pending:
      name = pending.pop()
      if name not in active:
        active.add(name)
        name_dir = utils.module_dir(name)
        if name_dir is not None:
          pending.extend(
              dep
              for dep in self._deps.get(name, ())
              if utils.module_dir(dep) == name_dir
          )
    removed = self._deps.keys() - active
    for name in removed:
      del self._deps[name]
      self._failed.discard(name)
    if removed:
      for deps in self._deps.values():
        deps.difference_update(removed)
    for path, names in list(self._path_to_modules.items()):
      names.difference_update(removed)
      if not names:
        del self._path_to_modules[path]
        self._files.unwatch(path)

  def _watch_file(self, module: types.ModuleType) -> bool:
    path = utils.source_path(module)
    if path is None:
      return False
    self._path_to_modules.setdefault(self._files.watch(path), set()).add(
        module.__name__
    )
    return True

  def _pin(self, module: types.ModuleType) -> None:
    """Marks a module and its local imports as never reloaded."""
    name = module.__name__
    if name in self._pinned:
      return
    self._pinned.add(name)
    self._deps.pop(name, None)
    if self._watch_file(module):
      for dep in utils.local_imports(module):
        self._pin(dep)

  def _watch(self, module: types.ModuleType) -> None:
    """Adds a module and its local imports to the reloadable set."""
    name = module.__name__
    if name in self._deps or name in self._pinned or name == '__main__':
      return
    if not self._watch_file(module):
      return
    self._deps[name] = set()
    self._update_deps(module)

  def _update_deps(self, module: types.ModuleType) -> None:
    for dep in utils.local_imports(module):
      self._watch(dep)
    self._deps[module.__name__] = {
        dep.__name__ for dep in utils.module_imports(module)
        if dep.__name__ in self._deps
    }

  def _warn_once(
      self, key: str, text: str, *, restart_module: str = ''
  ) -> None:
    """Warns once per ``key``; ``restart_module`` is reported as needing one."""
    if key not in self._warned:
      self._warned.add(key)
      _log(text, logging.WARNING)
      if restart_module:
        self._report(
            restart_module, messages.ReloadStatus.RESTART_REQUIRED, text
        )

  # -- Reloading ---------------------------------------------------------------

  def _reload_changed(self) -> None:
    """Reloads modules whose files changed, plus the modules importing them."""
    changed = set()
    for path in self._files.poll():
      names = self._path_to_modules.get(path, set())
      pinned = names & self._pinned
      if pinned:
        # TODO(matijak): Also surface a restart prompt in the WebViewer.
        text = f'{path} changed; restart required (not hot-reloadable).'
        _log(text, logging.WARNING)
        for name in sorted(pinned):
          self._report(name, messages.ReloadStatus.RESTART_REQUIRED, text)
      changed |= names & self._deps.keys()
    if not changed:
      return

    # Retry previous failures too: related files are often saved one by one.
    failed = set()
    reloaded = []
    for name in utils.reload_order(self._deps, changed | self._failed):
      module = sys.modules.get(name)
      if module is None:
        continue
      if self._deps[name] & failed:
        failed.add(name)  # Retry once its dependency reloads.
        continue
      try:
        utils.reload_module(module)
      except Exception as e:  # pylint: disable=broad-exception-caught
        # A syntax error's location is all that matters, not importlib frames.
        details = ''.join(
            traceback.format_exception_only(e)
            if isinstance(e, SyntaxError)
            else traceback.format_exception(e)
        ).rstrip('\n')
        _log(
            f'Reloading {name} failed; keeping the previous code.\n' + details,
            logging.ERROR,
        )
        self._report(name, messages.ReloadStatus.FAILED, details)
        failed.add(name)
        continue
      self._update_deps(module)
      reloaded.append(name)

    self._failed = failed
    if reloaded:
      _log('Reloaded ' + ', '.join(reloaded))
      self.generation += 1
      for name in reloaded:
        self._reloaded_in[name] = self.generation
        self._report(name, messages.ReloadStatus.OK)

  # -- Swapping ----------------------------------------------------------------

  def _update_plugins(
      self,
      registry: plugin_registry.PluginRegistry,
      state: _RegistryState,
      *,
      initial: bool = False,
  ) -> list[Any]:
    """Points plugins at their reloaded classes and rebuilds handler tables.

    Args:
      registry: The registry whose plugins to update.
      state: What this reloader has recorded for the registry.
      initial: On registration, instances may already use the latest class.

    Returns:
      Plugins whose class or external modules changed, in registry order.
    """
    since, state.seen_generation = state.seen_generation, self.generation
    affected = []
    swapped = False
    for plugin in registry.plugins:
      if id(plugin) not in state.isolated:
        continue
      old_cls = type(plugin)
      if self._reloaded_in.get(old_cls.__module__, 0) <= since:
        if not initial and any(
            self._reloaded_in.get(name, 0) > since
            for name in state.external.get(id(plugin), ())
        ):
          affected.append(plugin)
          # Saving a dependency permits a retry, not a success report.
          for key, failure in state.failures.items():
            if key[0] == id(plugin):
              failure.retry = True
        continue
      new_cls = utils.current_class(old_cls)
      if initial and new_cls is old_cls:
        continue
      # A reload leaves the names its module no longer defines bound to their
      # old values, so finding the old class means the module dropped it. A
      # class defined in a function cannot be looked up at all.
      if new_cls is None or new_cls is old_cls:
        cls_name = utils.class_name(old_cls)
        self._warn_once(
            f'missing:{cls_name}@{self.generation}',
            f'Cannot hot-reload {cls_name}: class was renamed or removed'
            ' from its module; restart required.',
            restart_module=old_cls.__module__,
        )
        continue
      try:
        plugin.__class__ = new_cls
      except TypeError as e:
        cls_name = utils.class_name(old_cls)
        self._warn_once(
            f'{cls_name}@{self.generation}',
            f'Cannot hot-reload {cls_name} ({e}); restart required.',
            restart_module=old_cls.__module__,
        )
        continue
      # If a class-level default was edited in the source file, drop the
      # shadowed instance attribute so the new default takes effect.
      for attr in list(vars(plugin)):
        if (
            attr in old_cls.__dict__
            and attr in new_cls.__dict__
            and not utils.same_default(
                old_cls.__dict__[attr], new_cls.__dict__[attr]
            )
        ):
          delattr(plugin, attr)
      swapped = True
      affected.append(plugin)
    if initial or swapped:
      self._install_guards(registry, state)
    if affected:
      _log('Updated ' + ', '.join(type(p).__qualname__ for p in affected))
    return affected

  def _wrap(
      self,
      state: _RegistryState,
      plugin: Any,
      fn: plugin_registry.Handler,
      *,
      gui: str | None = None,
  ) -> plugin_registry.Handler:
    """Applies the owner's error policy to a handler or hosted GUI."""
    if id(plugin) not in state.isolated:

      def passthrough(*args: Any) -> Any:
        try:
          return fn(*args)
        except Exception as err:
          # A caller can catch several nested errors and re-raise any of them.
          if state.escaping is not None:
            state.escaping.append(err)
          raise

      return passthrough

    cls = type(plugin)
    name = gui if gui is not None else getattr(fn, '__name__', None) or str(fn)
    key = (id(plugin), f'gui:{gui}' if gui is not None else name)
    label = f'{cls.__qualname__}.{name}'

    def guarded(message: messages.Message | None = None) -> Any:
      previous = state.failures.get(key) if state.failures else None
      retry = previous is not None and previous.retry
      if gui is not None and previous is not None and not retry:
        return None  # Skip broken panels until their code changes.

      outermost = state.escaping is None
      if outermost:
        state.escaping = []
      try:
        result = fn() if gui is not None else fn(message)
      except plugin_registry.HandledPluginError:
        raise
      except Exception as err:  # pylint: disable=broad-exception-caught
        if state.escaping and any(err is e for e in state.escaping):
          raise
        if isinstance(message, (messages.BuildGuiEvent, messages.HostGuiEvent)):
          unwind_imgui_frame()

        # Only model retries need a fresh traceback on repeated failures.
        loading = isinstance(message, messages.LoadModelEvent)
        if previous is None or retry or loading:
          details = traceback.format_exc().rstrip('\n')
          if previous is None or retry or previous.event.details != details:
            self._report_handler(
                state,
                key,
                cls.__module__,
                label,
                messages.ReloadStatus.FAILED,
                details,
            )
        if gui is not None:
          # Exit the host before its trailing End calls; the viewer unwinds.
          raise plugin_registry.HandledPluginError from err
        return loading  # Don't fall through to the default file loader.
      finally:
        if outermost:
          state.escaping = None

      # Yielding to a dropped file does not mean the builder recovered.
      if previous is not None and (
          result if isinstance(message, messages.LoadModelEvent) else retry
      ):
        self._report_handler(
            state, key, cls.__module__, label, messages.ReloadStatus.OK
        )
      return result

    return guarded


def unwind_imgui_frame() -> None:
  """Closes the ImGui/ImPlot Begin*/Push* calls a handler left open.

  Dear ImGui and ImPlot abort the process when a frame or plot is missing its
  ``End*()`` or ``Pop*()``, so without this an exception raised inside a window
  or plot (or between a push and its pop) would take the viewer down even
  though the exception itself is caught and logged. Unwinding to the state
  right after ``NewFrame()`` also keeps a half-built window or plot from
  leaking into the plugins that run after the failing one.

  Only call this on the viewer thread while an ImGui frame is open (for example
  from ``BuildGuiEvent`` or ``HostGuiEvent`` error paths): Dear ImGui's current
  context is process-global, so calling it from a sim-thread handler would
  unwind the viewer thread's active frame and abort on the viewer's next
  ``End*()``.
  """
  try:
    # Imported here so that the sim side never loads the UX bindings and the
    # happy path pays nothing.
    from mujoco.studio import ux  # pylint: disable=g-import-not-at-top
  except ImportError:
    return
  ux.unwind_imgui_frame()


# -----------------------------------------------------------------------------
# Process-wide switch.
# -----------------------------------------------------------------------------

_reloader: Reloader | None = None
_enable_lock = threading.Lock()


def enable(what: str = 'all') -> None:
  """Configures hot reloading for this process ('' disables it).

  Calling ``enable`` again updates what is reloaded.

  Args:
    what: What to reload; see ``Options.parse``.
  """
  global _reloader
  options = Options.parse(what)
  with _enable_lock:
    if not (options.model or options.plugins):
      _reloader = None
    elif _reloader is None or _reloader.options != options:
      _reloader = Reloader(options)


def register(registry: plugin_registry.PluginRegistry, host: Any) -> None:
  """Watches and isolates a registry's plugins before its first dispatch."""
  reloader = _reloader
  if reloader is not None and reloader.options.plugins:
    reloader.register(registry, host)


def watches_model() -> bool:
  """Returns whether the model file shown is reloaded when saved."""
  reloader = _reloader
  return reloader is not None and reloader.options.model


def watch_files(paths: Iterable[str]) -> FileWatcher | None:
  """Returns a watcher for the files a model is built from, if enabled.

  The watcher polls at the reloader's rate, so polling it every step is cheap.

  Args:
    paths: The files to watch.
  """
  reloader = _reloader
  if reloader is None or not reloader.options.model:
    return None
  return FileWatcher(paths, poll_interval=reloader.poll_interval)


def tick(registry: plugin_registry.PluginRegistry, host: Any) -> None:
  """Hot-reloads changed plugin modules into ``registry``, if enabled.

  Call once per frame or step, never from inside a handler.

  Args:
    registry: The registry to update.
    host: The object that owns ``registry`` (a Viewer or ViewerHandle).
  """
  reloader = _reloader
  if reloader is not None and reloader.options.plugins:
    reloader.tick(registry, host)
  elif isinstance(registry.wrapper_owner, Reloader):
    registry.rebuild_handlers()
