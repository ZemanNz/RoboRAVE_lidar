# Poznámky a budoucí nápady (Kybernoid 27)

## 1. Ověření strany nájezdu u 2- a 3-stěnných svíček
- Před finálním nájezdem ke svíčce typu `CORNER` (2 stěny) nebo `UBOX` (3 stěny) nejprve **zastavit před cílem** a znovu z LiDARu ověřit, z které strany je skutečně otevřený vstup — aby robot zaručeně nenarazil do stěny.

## 2. Záložní režim „hloupý robot“ (fallback na soutěž)
- Pro případ, že by na soutěži selhala mapová/plánovací logika (např. rozhodčí v hřišti, rušení LiDARu):
  - Jednoduchý reaktivní mód bez globální mapy.
  - Používat LiDAR jen jako virtuální „ultrazvuky“ kolem robota (vyhýbání stěnám, hledání nejbližší svíčky).
  - Dole hlídat **černou okrajovou čáru hřiště**, aby robot nikdy nevyjel ven.
  - Opakovat smyčku: jeď volným směrem → najdi svíčku → přijeď → sfoukni → couvni.
