"""Render report subsections as native disclosures after Markdown assigns heading IDs."""

from xml.etree.ElementTree import SubElement

from markdown.extensions import Extension
from markdown.treeprocessors import Treeprocessor


class Subsections(Treeprocessor):
    def run(self, root):
        # An H2 with subheadings introduces a main section, such as Stability Analysis.
        main_sections = {
            section["id"]
            for page in self.md.toc_tokens
            for section in page["children"]
            if section["level"] == 2 and section["children"]
        }
        blocks = list(root)
        del root[:]
        parents = [(0, root)]
        for block in blocks:
            if block.tag in ("h1", "h2", "h3", "h4", "h5", "h6"):
                level = int(block.tag[1])
                while parents[-1][0] >= level:
                    parents.pop()
                if level > 1 and block.get("id") not in main_sections:
                    details = SubElement(parents[-1][1], "details", {"class": "subsection"})
                    SubElement(details, "summary").append(block)
                    parents.append((level, details))
                    continue
            parents[-1][1].append(block)


class SubsectionExtension(Extension):
    def extendMarkdown(self, md):
        md.treeprocessors.register(Subsections(md), "report_subsections", 4)


def on_config(config):
    if not any(isinstance(ext, SubsectionExtension) for ext in config.markdown_extensions):
        config.markdown_extensions.append(SubsectionExtension())
