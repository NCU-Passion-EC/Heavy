#!/usr/bin/env python3
# python convert_gbk_to_utf8.py ./Module --recursive --all --no-backup
import argparse
from pathlib import Path

DEFAULT_EXTS = {
    '.txt', '.md', '.csv', '.log',
    '.c', '.h', '.cpp', '.hpp', '.cc', '.cxx',
    '.java', '.py', '.js', '.ts', '.html', '.htm',
    '.css', '.xml', '.json', '.properties', '.sql'
}

def is_valid_utf8(data: bytes) -> bool:
    try:
        data.decode('utf-8')
        return True
    except UnicodeDecodeError:
        return False

def main():
    parser = argparse.ArgumentParser(description='批量将 GBK/GB18030 文本文件转为 UTF-8')
    parser.add_argument('root', type=Path, help='要处理的目录')
    parser.add_argument('--recursive', action='store_true', help='递归处理子目录')
    parser.add_argument('--all', action='store_true', help='处理所有文件，不按扩展名过滤')
    parser.add_argument('--ext', nargs='*', default=None, help='只处理这些扩展名，如 --ext .txt .cpp')
    parser.add_argument('--from-enc', default='gb18030', help='源编码，默认 gb18030，兼容 GBK')
    parser.add_argument('--to-enc', default='utf-8', help='目标编码，默认 utf-8；需要 BOM 用 utf-8-sig')
    parser.add_argument('--no-backup', action='store_true', help='不生成 .gbk.bak 备份')
    parser.add_argument('--force', action='store_true', help='即使能按 UTF-8 解码也强制转换')
    args = parser.parse_args()

    if args.all:
        exts = set()
    elif args.ext is None:
        exts = DEFAULT_EXTS
    else:
        exts = {e.lower() if e.startswith('.') else '.' + e.lower() for e in args.ext}

    files = args.root.rglob('*') if args.recursive else args.root.glob('*')

    ok = skipped = failed = 0

    for p in files:
        if not p.is_file():
            continue

        if exts and p.suffix.lower() not in exts:
            continue

        data = p.read_bytes()

        # 已有 UTF-8 BOM，跳过
        if data.startswith(b'\xef\xbb\xbf'):
            print(f'跳过（已有 UTF-8 BOM）: {p}')
            skipped += 1
            continue

        # UTF-16/32 BOM，暂不处理
        if data.startswith((b'\xff\xfe', b'\xfe\xff')):
            print(f'跳过（UTF-16/32 BOM）: {p}')
            skipped += 1
            continue

        # 如果能严格按 UTF-8 解码，通常说明已经是 UTF-8 或纯 ASCII，跳过防止二次转换
        if not args.force and is_valid_utf8(data):
            print(f'跳过（可 UTF-8 解码，可能已是 UTF-8/ASCII）: {p}')
            skipped += 1
            continue

        try:
            text = data.decode(args.from_enc)
        except UnicodeDecodeError as e:
            print(f'失败（无法按 {args.from_enc} 解码）: {p} -> {e}')
            failed += 1
            continue

        # 备份原文件
        if not args.no_backup:
            bak = p.with_name(p.name + '.gbk.bak')
            if not bak.exists():
                bak.write_bytes(data)

        # 先写临时文件，再替换，降低写坏风险
        tmp = p.with_name(p.name + '.utf8.tmp')
        with open(tmp, 'w', encoding=args.to_enc, newline='') as f:
            f.write(text)
        tmp.replace(p)

        print(f'转换完成: {p}')
        ok += 1

    print(f'\n完成：转换 {ok}，跳过 {skipped}，失败 {failed}')

if __name__ == '__main__':
    main()