"""Luật bản đồ một chiều: vùng cấm, trạm sạc, vùng đệm, khả năng đi lại giữa các trạm.

Dùng chung cho settings.load_custom_map (đường thực sự dùng được) và Map Editor (kiểm tra)."""


def _reach(start, neighbours):
    seen, stack = {start}, [start]
    while stack:
        for node in neighbours.get(stack.pop(), ()):
            if node not in seen:
                seen.add(node)
                stack.append(node)
    return seen


def usable_edges(edges, forbidden):
    """Đường còn dùng được khi có vùng cấm.

    Bỏ mọi đoạn chạm vùng cấm, rồi bỏ dần các đoạn dẫn vào ngõ cụt do vùng cấm tạo ra (xe đi vào
    sẽ không quay đầu ra được trên đường một chiều)."""
    forbidden = {tuple(n) for n in forbidden}
    pairs = {(tuple(e["from"]), tuple(e["to"])) for e in edges}
    kept = {(a, b) for a, b in pairs if a not in forbidden and b not in forbidden}
    if forbidden:
        had_exit = {a for a, _ in pairs}
        while True:
            exits = {a for a, _ in kept}
            alive = {(a, b) for a, b in kept if b in exits or b not in had_exit}
            if alive == kept:
                break
            kept = alive
    return [e for e in edges if (tuple(e["from"]), tuple(e["to"])) in kept]


def _unreachable(stations, edges):
    """Trạm đầu tiên không có đường đi hoặc không có đường về so với các trạm khác, hoặc None."""
    forward, backward = {}, {}
    for e in edges:
        a, b = tuple(e["from"]), tuple(e["to"])
        forward.setdefault(a, []).append(b)
        backward.setdefault(b, []).append(a)
    root = stations[0]
    out, back = _reach(root, forward), _reach(root, backward)
    for node in stations:
        if node not in out:
            return node, "không có đường đi TỚI"
        if node not in back:
            return node, "không có đường đi RA khỏi"
    return None


def check_routes(pickups, deliveries, chargers, starts, edges, forbidden, waiting=()):
    """-> thông báo lỗi, hoặc None nếu mọi trạm đi lại được với nhau."""
    names = {}
    for i, node in enumerate(pickups, 1):
        names[tuple(node)] = f"Trạm nhận N{i}"
    for node, address in deliveries:
        names[tuple(node)] = f"Trạm giao T{address}"
    for i, node in enumerate(chargers, 1):
        names[tuple(node)] = f"Trạm sạc S{i}"
    for i, node in enumerate(waiting, 1):
        names[tuple(node)] = f"Ô đệm C{i}"
    if waiting and not chargers:
        return "Có vùng đệm nhưng chưa có trạm sạc nào!"
    forbidden = {tuple(n) for n in forbidden}
    for node, name in names.items():
        if node in forbidden:
            return f"{name} {node} nằm trong vùng cấm!"
    for node in starts:
        if tuple(node) in forbidden:
            return f"Vị trí xuất phát {tuple(node)} nằm trong vùng cấm!"
    chargers, buffers = [tuple(n) for n in chargers], {tuple(n) for n in waiting}
    usable = usable_edges(edges, forbidden)
    why = " (do vùng cấm hoặc chiều đường)" if forbidden else " (kiểm tra lại chiều đường)"
    bad = _unreachable(list(names), usable)
    if bad:
        return f"{names[bad[0]]} {bad[0]}: {bad[1]} trạm này{why}!"
    forward = {}
    for e in usable:
        forward.setdefault(tuple(e["from"]), []).append(tuple(e["to"]))
    for node in starts:
        if tuple(pickups[0]) not in _reach(tuple(node), forward):
            return f"Xe xuất phát tại {tuple(node)} không có đường tới các trạm{why}!"
    if chargers:
        # Xe đang sạc đứng yên lâu: khi mọi trạm sạc đều có xe, các trạm khác vẫn phải thông nhau.
        bad = _unreachable([n for n in names if n not in chargers and n not in buffers], usable_edges(edges, forbidden | set(chargers)))
        if bad:
            return (f"Trạm sạc nằm trên tuyến chính: khi có xe đang sạc, {names[bad[0]]} {bad[0]} bị chặn. "
                    "Hãy đặt trạm sạc ở nhánh phụ.")
    if waiting:
        zone = set(chargers) | buffers
        bad = _unreachable([n for n in names if n not in zone], usable_edges(edges, forbidden | zone))
        if bad:
            return (f"Vùng đệm nằm trên tuyến chính: khi có xe chờ sạc, {names[bad[0]]} {bad[0]} bị chặn. "
                    "Hãy đặt vùng đệm ở nhánh phụ.")
        for node in chargers:
            # Xe sạc xong phải ra được khi vùng đệm và các trạm sạc khác đều có xe, nếu không sẽ kẹt nhau.
            forward = {}
            for e in usable_edges(edges, forbidden | (zone - {node})):
                forward.setdefault(tuple(e["from"]), []).append(tuple(e["to"]))
            if tuple(pickups[0]) not in _reach(node, forward):
                return (f"{names[node]} {node}: đường ra phải đi qua vùng đệm hoặc trạm sạc khác, xe sạc xong sẽ "
                        "kẹt. Hãy thêm lối ra riêng.")
    return None
