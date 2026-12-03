"""Indication « Service Changed » après une mise à jour du firmware.

Android garde en cache les poignées GATT d'un appareil lié. La debug ajoute la console GUS avant le service du
compagnon (NUS) : passer de la release à la debug (ou l'inverse) déplace les poignées de NUS, et le téléphone
écrit et lit aux mauvais endroits (MeshCore Open ne lit plus contacts ni messages, constaté le 27/11).
Au démarrage de la pile, le cœur compare une empreinte de l'image à celle mémorisée en NVDS ; si elle a changé,
ble_gatts_service_changed() marque les liaisons et la pile envoie l'indication à la connexion suivante de chaque
appareil lié, qui vide son cache et redécouvre les services.
"""
from conftest import MAGIC, preset, GUARD  # noqa: F401
from helpers import unplug
from twin import T1000A
from twin.companion import Companion, NUS_RX

BOOT_MS = 3000


def boot(elf, flash, old=None):
    """Démarre `elf` sur `flash` ; avec `old`, reprend ses liaisons et le cache du téléphone (avant la pile BLE)."""
    n = T1000A(elf, flash=flash)
    if old is not None:
        n.ble.bonds = {a: dict(b) for a, b in old.ble.bonds.items()}
        n.phone.gatt_cache = True
        n.phone.cache = dict(old.phone.cache)
    unplug(n)
    n.run(BOOT_MS)
    return n


def marks(n):
    return len(n.tw.events('ble_service_changed'))


def test_marque_au_premier_demarrage_puis_plus(meshcore_elf):
    n = boot(meshcore_elf, preset(guard=MAGIC + b'\x00'))
    assert marks(n) == 1, 'NVDS sans empreinte : image considérée comme nouvelle'
    n.tw.reset('redémarrage')
    n.run(BOOT_MS)
    assert marks(n) == 1, 'même image : pas de nouvelle indication'


def reflash(old, elf):
    """Nouvelle image chargée par-dessus la Flash de `old` (NVDS conservée), comme un flash par le bootloader."""
    return boot(elf, bytes(old.tw.flash), old)


def test_release_vers_debug_le_telephone_redecouvre(meshcore_release_elf, meshcore_debug_elf):
    a = boot(meshcore_release_elf, preset(guard=MAGIC + b'\x00'))
    a.phone.gatt_cache = True
    Companion(a).start().device_query()
    old_rx = a.phone.cache[NUS_RX]

    b = reflash(a, meshcore_debug_elf)
    assert marks(b) == 1, 'nouvelle image : liaisons marquées'
    assert b.ble.find(NUS_RX) != old_rx, 'la console GUS déplace bien les poignées de NUS'
    c = Companion(b).start()
    assert any(e[1] == 'service_changed' for e in b.phone.events), 'indication reçue par le téléphone lié'
    r = c.device_query()
    assert any(d['code'] == 13 for d in r), f'le compagnon répond après redécouverte : {r}'
    assert not b.ble.bonds[b.phone.addr].get('svc_changed'), 'marque effacée une fois l\'indication envoyée'

    b.tw.reset('redémarrage')
    b.run(BOOT_MS)
    assert marks(b) == 1, 'même image après un redémarrage : pas de nouvelle marque'


def test_sans_indication_le_cache_casse_le_compagnon(meshcore_release_elf, meshcore_debug_elf):
    """Témoin : le défaut du 27/11 se reproduit si la marque n'est pas posée."""
    a = boot(meshcore_release_elf, preset(guard=MAGIC + b'\x00'))
    a.phone.gatt_cache = True
    Companion(a).start().device_query()
    b = reflash(a, meshcore_debug_elf)
    for bond in b.ble.bonds.values():
        bond.pop('svc_changed', None)
    c = Companion(b)
    try:
        c.start()
        r = c.device_query()
    except AssertionError:
        r = []
    assert not any(d['code'] == 13 for d in r), 'poignées périmées : le compagnon ne doit pas répondre'


def test_console_blelog(meshcore_debug_elf):
    from helpers import Console
    n = boot(meshcore_debug_elf, preset(guard=MAGIC + b'\x00'))
    r = Console(n).open().send('blelog')
    assert 'new at this boot' in r, r
    n.tw.reset('redémarrage')
    n.run(BOOT_MS)
    r = Console(n).open().send('blelog')
    assert ': unchanged' in r, r
