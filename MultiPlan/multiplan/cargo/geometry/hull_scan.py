from typing import Callable, Iterable, List, Optional, Tuple

from multiplan.cargo.geometry.iges_z_values import make_igs_z_values_func


def min_z_below_limit(z_values: List[float], z_limit: float = 900.0) -> bool:
    return bool(z_values) and min(z_values) < z_limit


def find_first_x_from_both_edges(
    y_candidates: Iterable[float],
    x_candidates: Iterable[float],
    get_z_values: Callable[[float, float], List[float]],
    z_limit: float = 900.0,
) -> List[Tuple[float, Optional[float], Optional[float]]]:
    xs = list(x_candidates)
    if not xs:
        raise ValueError("x_candidates cannot be empty")

    results = []
    for y in y_candidates:
        left_x = None
        right_x = None
        cache = {}

        for x in xs:
            cache[x] = get_z_values(x, y)
            if min_z_below_limit(cache[x], z_limit=z_limit):
                left_x = x
                break

        for x in reversed(xs):
            if x not in cache:
                cache[x] = get_z_values(x, y)
            if min_z_below_limit(cache[x], z_limit=z_limit):
                right_x = x
                break

        results.append((y, left_x, right_x))

    return results


def find_edge_x_by_igs(
    igs_path: str,
    y_candidates: Iterable[float],
    x_candidates: Iterable[float],
    z_limit: float = 900.0,
    tol: float = 1e-7,
) -> List[Tuple[float, Optional[float], Optional[float]]]:
    get_z_values = make_igs_z_values_func(igs_path, tol=tol)
    return find_first_x_from_both_edges(
        y_candidates=y_candidates,
        x_candidates=x_candidates,
        get_z_values=get_z_values,
        z_limit=z_limit,
    )
