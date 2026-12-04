"""Heure du nœud réglée par le GNSS, sans l'appli (relevé du 03/12 : après un redémarrage, la première fenêtre
GNSS a donné une position sans régler l'heure, −1635 s jusqu'à la fenêtre suivante, 10 min plus tard).

Le firmware ne tentait le réglage qu'une fois par fenêtre, 3 s après le début du temps valide ; si le récepteur
n'avait pas encore de date (RMC sans date, MicroNMEA garde 0), la tentative sautait et la fenêtre se fermait
quand même. Correctif : la fenêtre attend une date valide (au plus GPS_TIME_SYNC_WAIT_S = 30 s de temps valide).
"""
import pytest
from twin import T1000A
from twin.companion import Companion

MIN = 60_000
CLI, CLI_REPLY = 66, 29


def cli(c, line):
    r = [d for d in c.query(bytes([CLI]) + line.encode(), expect=CLI_REPLY) if d['code'] == CLI_REPLY]
    assert r, f'pas de réponse à « {line} »'
    return r[0]['raw'][1:].decode()


def boot(elf, date_after_s, rollover_s=0):
    n = T1000A(elf, name=f'heure{date_after_s}-{rollover_s}')
    n.gnss.fix(49.65, 0.32, 100.0)
    n.gnss.date_after_s = date_after_s
    n.gnss.rollover_s = rollover_s
    n.run(4000)
    c = Companion(n).start()
    c.app_start()                       # pas de set_time : seule le GNSS peut régler l'heure
    return n, c


def gnss_on_s(n):
    """Durée de la première fenêtre d'allumage du GNSS (s), None si toujours allumé."""
    ev = sorted([(t, 1) for t, _ in n.tw.events('gnss_on')] + [(t, 0) for t, _ in n.tw.events('gnss_off')])
    on = [t for t, k in ev if k]
    off = [t for t, k in ev if not k and on and t > on[0] + 64_000_000]    # ignore l'impulsion de reset
    return (off[0] - on[0]) / 64e6 if off else None


@pytest.mark.parametrize('date_after_s', [0, 8])
def test_heure_reglee_des_la_premiere_fenetre(meshcore_elf, date_after_s):
    n, c = boot(meshcore_elf, date_after_s)
    assert cli(c, 'gps on') == 'OK' and cli(c, 'gps period 10m') == 'OK'
    n.run(2 * MIN)                      # première fenêtre seulement (la suivante est à 10 min)
    gps = int(n.gnss.utc().timestamp())
    t = c.device_time()
    assert t is not None and abs(t - gps) <= 2, \
        f'heure du nœud {t} contre GNSS {gps} (écart {None if t is None else t - gps} s), date après {date_after_s} s'
    on = gnss_on_s(n)
    assert on is not None and on < 60, f'fenêtre de {on} s : elle doit se fermer une fois l\'heure réglée'


def test_date_2080_ignoree(meshcore_elf):
    """Boîtier, 03/12/2026 : après la mise sous tension, l'AG3335 donne le 05/01/2080 pendant 25 à 55 s, parfois
    avec une position. Pris tel quel, le nœud passerait en 2080 et l'appli ne pourrait plus le corriger (elle
    n'avance que l'heure). Le firmware ignore une date hors plage (avant sa compilation, ou à plus de 10 ans)."""
    n, c = boot(meshcore_elf, 0, rollover_s=20)
    assert cli(c, 'gps on') == 'OK' and cli(c, 'gps period 10m') == 'OK'
    n.run(2 * MIN)
    gps = int(n.gnss.utc().timestamp())
    t = c.device_time()
    assert t is not None and abs(t - gps) <= 2, f'heure du nœud {t} contre GNSS {gps} (écart {t - gps} s)'
    on = gnss_on_s(n)
    assert on is not None and on < 60, f'fenêtre de {on} s'


def test_premiere_position_tardive(meshcore_elf):
    """Boîtier, 03/12/2026 : après un redémarrage, première position au-delà de 120 s (133 s, puis ~6 min). La limite
    de la fenêtre passe de GPS_FIRST_FIX_TIMEOUT à 120 s dès que la position est enregistrée : la fenêtre se fermait
    à la première position, sans régler l'heure (réglée seulement à la fenêtre suivante, 10 min plus tard)."""
    n, c = boot(meshcore_elf, 0)
    n.gnss.ttff_s = 150
    n.gnss.sky = 5                      # satellites captés avant la position : pas de fermeture « en intérieur »
    assert cli(c, 'gps on') == 'OK' and cli(c, 'gps period 10m') == 'OK'
    n.run(4 * MIN)                      # première fenêtre seulement
    gps = int(n.gnss.utc().timestamp())
    t = c.device_time()
    assert t is not None and abs(t - gps) <= 2, f'heure du nœud {t} contre GNSS {gps} (écart {t - gps} s)'
    on = gnss_on_s(n)
    assert on is not None and on < 200, f'fenêtre de {on} s : elle doit se fermer une fois l\'heure réglée'
