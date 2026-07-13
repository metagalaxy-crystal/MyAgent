import os
import re
from html.parser import HTMLParser


class HTMLToMarkdownParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.md_lines = []
        self.indent = 0
        self.in_pre = False
        self.in_code = False
        self.pre_content = []
        self.in_table = False
        self.table_rows = []
        self.table_row = []
        self.table_cell = ''
        self.in_th = False
        self.in_td = False
    
    def handle_starttag(self, tag, attrs):
        if tag == 'h1':
            self.md_lines.append('')
            self.md_lines.append('# ')
        elif tag == 'h2':
            self.md_lines.append('')
            self.md_lines.append('## ')
        elif tag == 'h3':
            self.md_lines.append('')
            self.md_lines.append('### ')
        elif tag == 'h4':
            self.md_lines.append('')
            self.md_lines.append('#### ')
        elif tag == 'p':
            self.md_lines.append('')
        elif tag == 'ul':
            self.md_lines.append('')
        elif tag == 'ol':
            self.md_lines.append('')
        elif tag == 'li':
            self.md_lines.append('\n' + '  ' * self.indent + '- ')
        elif tag == 'pre':
            self.in_pre = True
            self.pre_content = []
            self.md_lines.append('')
        elif tag == 'code':
            if self.in_pre:
                pass
            else:
                self.md_lines.append('`')
                self.in_code = True
        elif tag == 'table':
            self.md_lines.append('')
            self.in_table = True
            self.table_rows = []
        elif tag == 'tr':
            self.table_row = []
        elif tag == 'th':
            self.table_cell = ''
            self.in_th = True
        elif tag == 'td':
            self.table_cell = ''
            self.in_td = True
        elif tag == 'strong':
            self.md_lines.append('**')
        elif tag == 'div':
            pass
        elif tag == 'span':
            pass
        elif tag == 'br':
            self.md_lines.append('\n')
    
    def handle_endtag(self, tag):
        if tag in ['h1', 'h2', 'h3', 'h4']:
            self.md_lines.append('\n')
        elif tag == 'p':
            self.md_lines.append('\n')
        elif tag == 'ul':
            self.md_lines.append('')
            self.indent = max(0, self.indent - 1)
        elif tag == 'ol':
            self.md_lines.append('')
            self.indent = max(0, self.indent - 1)
        elif tag == 'li':
            self.indent += 1
        elif tag == 'pre':
            self.in_pre = False
            code_content = '\n'.join(self.pre_content)
            self.md_lines.append('```')
            self.md_lines.append(code_content)
            self.md_lines.append('```\n')
        elif tag == 'code':
            if not self.in_pre:
                self.md_lines.append('`')
                self.in_code = False
        elif tag == 'table':
            self._convert_table()
        elif tag == 'tr':
            self.table_rows.append(self.table_row)
        elif tag == 'th':
            self.in_th = False
            self.table_row.append(self.table_cell)
        elif tag == 'td':
            self.in_td = False
            self.table_row.append(self.table_cell)
        elif tag == 'strong':
            self.md_lines.append('**')
    
    def handle_data(self, data):
        if self.in_pre:
            self.pre_content.append(data)
        elif self.in_th:
            self.table_cell += data.strip()
        elif self.in_td:
            self.table_cell += data.strip()
        else:
            self.md_lines.append(data.strip())
    
    def _convert_table(self):
        if not self.table_rows:
            return
        header = '| ' + ' | '.join(self.table_rows[0]) + ' |'
        separator = '| ' + ' | '.join(['---'] * len(self.table_rows[0])) + ' |'
        self.md_lines.append(header)
        self.md_lines.append(separator)
        for row in self.table_rows[1:]:
            self.md_lines.append('| ' + ' | '.join(row) + ' |')
        self.md_lines.append('')
    
    def get_markdown(self):
        return ''.join(self.md_lines).strip()


def html_to_markdown(html_content):
    parser = HTMLToMarkdownParser()
    parser.feed(html_content)
    return parser.get_markdown()


def convert_all_html_files():
    strategy_dir = 'strategy'
    
    if not os.path.exists(strategy_dir):
        print(f"目录 {strategy_dir} 不存在")
        return
    
    html_files = [f for f in os.listdir(strategy_dir) if f.endswith('.html')]
    
    for html_file in html_files:
        html_path = os.path.join(strategy_dir, html_file)
        md_file = html_file.replace('.html', '.md')
        md_path = os.path.join(strategy_dir, md_file)
        
        print(f"正在转换: {html_file} -> {md_file}")
        
        with open(html_path, 'r', encoding='utf-8') as f:
            html_content = f.read()
        
        md_content = html_to_markdown(html_content)
        
        with open(md_path, 'w', encoding='utf-8') as f:
            f.write(md_content)
        
        print(f"转换完成: {md_path}")


if __name__ == '__main__':
    convert_all_html_files()
