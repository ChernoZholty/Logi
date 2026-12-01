# Mio3 Flex — Persistent Curves

Аддон создаёт нативные Bezier-контроллеры для выделенных открытых Edge Loop и связывает их с исходным мешем.

## Как устроена кривая

- Узлы Bezier являются управляющими точками сплайна.
- Обе ручки каждой точки имеют тип **Free** и рассчитываются по касательным Mio3 Flex.
- При перемещении узлов ручки пересчитываются, поэтому отображаемая Bezier-кривая повторяет форму сплайна Mio3 Flex.
- **Roundness** использует то же ограничение длины касательных, что и алгоритм Mio3 Flex.
- **Segments** задаёт одинаковое число шагов вычисления для кривой и синхронизации меша.

## Установка

1. Установите ZIP через Preferences → Extensions → Install from Disk.
2. Включите **Mio3 Flex - Persistent Curves**.
3. Оригинальный Mio3 Flex не требуется для работы этого аддона, но может быть установлен отдельно.

## Рабочий процесс

1. Перейдите в Edit Mode исходного меша.
2. Выделите один или несколько **открытых** Edge Loop.
3. В Sidebar → **Mio3** укажите коллекцию для новых объектов (необязательно).
4. Нажмите **Create from Selection**.
5. Каждый loop получит отдельный объект Curve, если не выбран объект назначения для добавления новых сплайнов.
6. Для добавления следующих Edge Loop отметьте галочкой нужную группу в секции **Splines** панели исходного меша.
7. Перемещайте узлы Bezier в Edit Mode. Связанный меш будет обновляться автоматически, если включён Live Link.
8. Для сварки выдели минимум два Bezier-якоря в одном или нескольких объектах-контроллерах, находящихся в Edit Mode, затем нажми **Weld Selected Points** в панели аддона. Точки останутся в своих исходных кривых, но будут следовать друг за другом при перемещении любой из них.
9. Чтобы разорвать связь одной точки, найди её в списке **Welded Points** в панели активного контроллера и нажми **Unweld** напротив неё. Остальные участники группы продолжат следовать друг за другом, если их осталось хотя бы два.
10. В секции **Splines** создай группу, выдели другие controller Curve-объекты и нажми стрелку напротив группы. Их сплайны будут перенесены в один Curve-объект, а исходные объекты удалены.

## Параметры

- **Live Link** — автоматически обновлять меш при редактировании кривой.
- **Segments** — разрешение кривой и вычисления меша.
- **Alt+S** — интерактивная настройка Roundness контроллера; вверх увеличивает, вниз уменьшает.
- **Roundness** — ограничение длины касательных Mio3 Flex.
- **Alt+S** в Edit Mode контроллера — интерактивно изменить общий Roundness: движение мыши вверх/вниз меняет значение, колесо мыши даёт шаг 0.05 (Shift+колесо — 0.01), Ctrl округляет до 0.1. ЛКМ/Enter подтверждает, ПКМ/Esc отменяет. На обычных Curve-объектах Alt+S продолжает менять радиус точек штатным инструментом Blender.
- **Append new splines here** — галочка внутри списка групп; новые Edge Loop будут добавляться в отмеченную группу.
- **Create Group** — создать пустой controller Curve-объект.
- **Стрелка справа от группы** — перенести в неё все выделенные controller Curve-объекты как дополнительные сплайны. Перенос сохраняет мировое положение геометрии, привязки к вершинам и Weld-связи. Объединять можно только контроллеры, привязанные к одному мешу, либо все отвязанные контроллеры. Для всех сплайнов группы используются настройки Segments и Roundness группы назначения.
- **Sync Mesh Now** — принудительно синхронизировать меш.
- **Alt + ЛКМ** — выбрать ближайший начальный или конечный Bezier-якорь. Обычный ЛКМ полностью остаётся штатному Blender; дополнительной зоны перехвата кликов больше нет.
- **Edit Mesh** — переключиться на исходный меш.
- **Detach Link** — отвязать контроллер, сохранив оба объекта.
- **Delete Controller** — удалить контроллер; текущая форма меша сохраняется.

У всех сплайнов одного объекта общие значения Segments и Roundness.

## Диагностика

1. Откройте **Edit → Preferences → Add-ons → Mio3 Flex - Persistent Curves**.
2. Включите **Enable Diagnostic Logging**.
3. Повторите действия, при которых возникает проблема.
4. Там же нажмите **Save Debug Log** и отправьте полученный `.log`.

Лог записывает ошибки обработчика обновлений, пересчёт ручек, результаты синхронизации и восстановление связей после открытия `.blend`. По умолчанию логирование выключено; настройка хранится в пользовательских Preferences, а не в `.blend`.

## Ограничения

- Поддерживаются только **открытые** Edge Loop.
- Топология исходного меша не должна сильно меняться после создания связи: удаление или добавление вершин может нарушить индексы.
- У всех сплайнов одного объекта общие Segments и Roundness.
- После Weld не меняй порядок и количество точек в соответствующих сплайнах: связи хранят индексы точек.
- Не используй **F (Make Segment)** на связанных контроллерах: слияние сплайнов ломает таблицу привязок. При расхождении Live Link для этого контроллера отключается автоматически.
- Удаление/добавление вершин на целевом меше (даже далеко от кривых) делает индексы вершин недействительными; Live Link для затронутого контроллера ставится на паузу.
- Mirror и ограничения по осям оригинального Mio3 Flex пока не портированы.

## Лицензия

GPL-3.0-or-later. Алгоритм сплайна адаптирован из оригинального Mio3 Flex.


## 1.1.20

- F (Make Segment) / structural changes: if spline count no longer matches bindings, live sync is paused for that controller only (with a clear console message) instead of silently desyncing everything.
- Topology guard: live sync skips when the target mesh vertex count changes after binding (e.g. deleting edges elsewhere), preventing index-based chaos.
- Performance: fingerprint cache skips redundant syncs; handle rewrite epsilon relaxed; mesh.update only when positions actually change.
- Preferences: **Hide Curve Handles** checkbox (default on) to show native Bezier handles again when needed.
- Preferences: separate colors for welded control points and selected welded points.
- Welded anchors are drawn with the dedicated weld colors in the viewport overlay.

## 1.1.5

- Fixed defensive registration of Scene-level Debug Log and collection properties.
- The sidebar no longer crashes if Debug Log RNA properties are missing after a partial add-on reload; it attempts to restore them safely.

## 1.1.6

- Moved diagnostic logging switch from the 3D View sidebar into Preferences → Add-ons.
- Added a Preferences button for exporting the diagnostic log.
- Offset the unused outer handles at the first and last Bezier points, making endpoint anchors easier to select without changing the evaluated curve.


## 1.1.7

- Added a screen-space endpoint selection dead zone: click near the first or last Bezier anchor prioritizes the anchor over its coincident handle.
- Added an adjustable endpoint pick radius in Preferences → Add-ons.
- Normal Blender selection remains unchanged outside the dead zone; Shift+click extends the current selection.


## 1.1.8

- Endpoint anchor priority now works with ordinary LMB and Shift+LMB; no modifier is required.
- Clicks outside the endpoint hit radius pass through to Blender unchanged.


## 1.1.9

- Added Alt+S modal adjustment for the controller-wide Mio3 Flex Roundness value.
- Preserved Blender's native Alt+S radius tool for regular Curve objects.


## 1.1.10

- Fixed a UI draw-context error: controller lookup is now read-only and no longer writes UUID custom properties while the sidebar is drawing.
- Legacy links remain discoverable by object name; UUID assignment stays in safe creation/load/update contexts.

## 1.1.11

- Added Weld Selected Points for selected Bezier anchors across multiple controller objects in multi-object Edit Mode.
- Welded anchors initially collapse to the average world-space position and remain separate points in their original curves.
- Moving any welded anchor moves the other members to the same position; weld groups are stored in the .blend file.
- Welding an already-welded point into a new weld merges the affected groups.
- The Weld button appears in the add-on panel only when selected anchors belong to at least two controller objects.

## 1.1.12

- Added an individual **Unweld** button for every welded anchor shown in the active controller's sidebar panel. Unwelding one point removes only that member; remaining members stay welded if at least two remain.
- Weld now supports selecting multiple Bezier anchors within the same controller object, as well as across multiple controller objects.
- Restored Alt+LMB endpoint picking while keeping ordinary LMB and Shift+LMB support.


## 1.1.13

- Reorganized the 3D View sidebar into collapsible sections for creation, controller settings, welding, mesh actions, and link management.
- Moved workflow instructions, shortcuts, and explanatory text into a separate **Help & Info** section at the bottom of the panel.


## 1.1.14

- Added a **Splines** section with Create Group, per-group Append Target checkboxes, and a right-arrow action that merges selected controller objects into the destination controller as additional splines.
- Controller geometry is copied in world space, per-spline mesh bindings are appended, and Weld group references are remapped to the destination object. Source controller objects are removed after a successful transfer.
- Merging is limited to controllers linked to the same mesh, or controllers that are all unlinked, because one controller group has one mesh target.
- Removed the normal-LMB endpoint hit-zone/dead-zone and its radius preference. Alt+LMB remains as the explicit nearest-endpoint selection gesture; ordinary LMB is no longer intercepted.


## 1.1.15

- Added a viewport color overlay for Mio3 Flex controller objects only. Controller spline lines, Bezier anchors, handle guides, and handle points use a separate teal palette so they remain visually distinct from ordinary mesh topology.
- Selected anchors and handles are left to Blender's native selection colors.
- Added color pickers in Preferences → Add-ons → Mio3 Flex - Persistent Curves.


## 1.1.16

- Fixed the viewport overlay shader identifier for Blender 5.3: uses `UNIFORM_COLOR` instead of the unsupported `3D_UNIFORM_COLOR`.
- Added a one-time `VIEWPORT COLOR OVERLAY DRAW OK` diagnostic entry after the first successful viewport draw.
- Throttled repeated identical overlay errors so a draw callback failure cannot flood the diagnostic log every frame.


## 1.1.17

- Controller color overlay is now drawn only while a tagged controller object is in Edit Mode.
- Native Bezier handles are hidden in that viewport while editing a controller, and the previous per-viewport handle display setting is restored when leaving Edit Mode or disabling the add-on. The custom overlay no longer draws handle guides or handle points.
- Added an inverse anchor-priority deadzone for ordinary LMB / Shift+LMB: clicks within the configurable radius around a controller anchor select the anchor instead of a nearby handle. Handle hit areas are blocked separately so handles cannot be selected. Alt+LMB still selects the nearest open-spline endpoint anchor.
- Added **Anchor Priority Deadzone** and **Deadzone Radius** controls in Preferences → Add-ons → Mio3 Flex - Persistent Curves. Disabling anchor priority restores regular click selection away from handles, while handle picking remains disabled.
- The Welding panel now highlights the weld group(s) containing the currently selected anchor and marks their corresponding Unweld rows.


## 1.1.18

- Restored native Blender selection for ordinary LMB and Shift+LMB. Removed the anchor-priority operator, deadzone preferences, and handle-hit suppression so the add-on no longer intercepts normal point-selection clicks.
- Bezier handle guides remain visually hidden while editing controller objects, but the add-on no longer intercepts ordinary clicks or blocks native point selection. The previous per-viewport handle display setting is restored when leaving Edit Mode or disabling the add-on.
- Controller anchor markers are drawn for both selected and unselected points, so the colored marker remains visible after selecting a controller point.
- Alt+LMB endpoint picking and Alt+S Mio3 Flex Roundness remain available.


## 1.1.19

- Selected controller anchors now use a separate configurable color from unselected anchors, including when a Bezier handle itself is selected.
- Added Preferences controls for selected point color, line thickness, marker size, and marker shape (Blender-style, Square, Circle).
- Controller markers are generated in world space, so they shrink naturally as the viewport zooms out instead of remaining oversized screen-space dots.
- Native Bezier handles are hidden only when the current multi-object Edit Mode session contains add-on controller Curve objects exclusively. If an ordinary Curve is also being edited, native handles remain visible for all curves because Blender exposes handle visibility as a viewport-wide overlay setting.
- Added recovery for a stale `display_handle = NONE` state that older versions could leave behind after a reload.
