"""Stage 1 of routing (run on the freshly built board, before stitch_planes.py):
the two AMC output pairs, their RC filters into the ADS1115s, and the branches to the test pads / J2.
Guides keep each pair together; the V pair runs under C17/C18, the I pair under C8/C9 and U1 to U2's filter."""
import kipc
from route import DOC, route, tmp_keepout, save
from sk import run

AF = '/Analog front end/'


def main():
    c = kipc.Client()
    tmp_keepout(c, True)
    try:
        run(c, ['Uv1:11', 'R3:1', 'Uv1:10', 'R4:1'], guide=[(147.0, 108.85), (154.0, 108.85), (154.0, 103.5)], novia=True)
        run(c, ['Ui1:11', 'R13:1', 'Ui1:10', 'R14:1'],
            guide=[(147.0, 93.95), (165.5, 93.95), (167.6, 91.8), (167.6, 86.8)], novia=True)
        route(c, ['Net-(U1-AIN0)', 'Net-(U1-AIN1)', 'Net-(U2-AIN2)', 'Net-(U2-AIN3)'], 'BL_F_Cu', 8000)
        # V branch: off the V pair's lower corner straight down to TP18/TP19 and J2.5/J2.6
        bad = route(c, [AF + 'OutP_v', AF + 'OutN_v'], 'BL_F_Cu', 10000)
        # I branch: B.Cu pair from under U1 down to J2.7/J2.8 (THT) and the TP20/TP21 pads
        bad.update(route(c, [AF + 'OutP_I', AF + 'OutN_I'], 'BL_B_Cu', 10000))
        print('analog failures:', bad)
    finally:
        tmp_keepout(c, False)
        save(c)


if __name__ == '__main__':
    main()
