from fpv_kursova.gz_obstacle import facing


def test_wall_faces_drone():
    assert facing((0, 0), (0.7, 2.6), 1.2, 0.3) == (1.2, 0.3)
    assert facing((0, 0), (-3, 0.5), 1.2, 0.3) == (0.3, 1.2)
