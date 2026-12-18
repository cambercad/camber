"""Open the smoke-test solid in the optional OpenGL viewer."""

from smoke import build


if __name__ == "__main__":
    part, solid = build()
    solid.show()
