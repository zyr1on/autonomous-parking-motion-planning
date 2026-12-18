"""python -m autopark.report build | refs"""
import sys

if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "build"
    if cmd == "build":
        from .build import main
        main()
    elif cmd == "refs":
        from .refcheck import main as check
        from .refbuild import build
        check()
        build()
    else:
        sys.exit("usage: python -m autopark.report [build|refs]")
