import os
import re


def clean_md_file(file_path):
    with open(file_path, 'r', encoding='utf-8') as f:
        content = f.read()
    
    # 找到正文开始的位置：寻找第一个以 "# " 或 "## " 开头的行
    lines = content.split('\n')
    
    # 找到第一个有效的标题行
    start_idx = 0
    for i, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith('# ') or stripped.startswith('## ') or stripped.startswith('### ') or stripped.startswith('#### '):
            start_idx = i
            break
    
    # 如果没有找到标题，尝试找到正文内容（非CSS样式内容）
    if start_idx == 0 and lines:
        for i, line in enumerate(lines):
            stripped = line.strip()
            # 跳过CSS样式内容
            if stripped and not stripped.startswith('*') and not stripped.startswith('body') and not stripped.startswith('.'):
                start_idx = i
                break
    
    # 提取从start_idx开始的内容
    cleaned_lines = lines[start_idx:]
    
    # 移除末尾的空行
    while cleaned_lines and not cleaned_lines[-1].strip():
        cleaned_lines.pop()
    
    cleaned_content = '\n'.join(cleaned_lines)
    
    with open(file_path, 'w', encoding='utf-8') as f:
        f.write(cleaned_content)
    
    print(f"已清理: {file_path}")


def clean_all_md_files():
    strategy_dir = 'strategy'
    
    if not os.path.exists(strategy_dir):
        print(f"目录 {strategy_dir} 不存在")
        return
    
    md_files = [f for f in os.listdir(strategy_dir) if f.endswith('.md')]
    
    for md_file in md_files:
        md_path = os.path.join(strategy_dir, md_file)
        clean_md_file(md_path)


if __name__ == '__main__':
    clean_all_md_files()
