//! Lists the statements of Rust source files, one per line:
//! file, start line, start column, end line, end column, separated by tabs.
//!
//! A statement is a `syn::Stmt` inside a function, except items. Functions and modules marked
//! `#[test]` or `#[cfg(test)]` are left out. Statements inside macro invocations are not seen.

use syn::visit::{self, Visit};
use syn::{Attribute, ImplItemFn, ItemFn, ItemImpl, ItemMod, Meta, Stmt, spanned::Spanned};

struct Lister<'a> {
    file: &'a str,
    functions: u32,
}

fn is_test_only(attrs: &[Attribute]) -> bool {
    attrs.iter().any(|a| match &a.meta {
        Meta::Path(path) => path.is_ident("test"),
        Meta::List(list) => list.path.is_ident("cfg") && list.tokens.to_string() == "test",
        Meta::NameValue(_) => false,
    })
}

impl<'ast> Visit<'ast> for Lister<'_> {
    fn visit_item_mod(&mut self, item: &'ast ItemMod) {
        if !is_test_only(&item.attrs) {
            visit::visit_item_mod(self, item);
        }
    }

    fn visit_item_impl(&mut self, item: &'ast ItemImpl) {
        if !is_test_only(&item.attrs) {
            visit::visit_item_impl(self, item);
        }
    }

    fn visit_item_fn(&mut self, item: &'ast ItemFn) {
        if !is_test_only(&item.attrs) {
            self.functions += 1;
            visit::visit_item_fn(self, item);
            self.functions -= 1;
        }
    }

    fn visit_impl_item_fn(&mut self, item: &'ast ImplItemFn) {
        if !is_test_only(&item.attrs) {
            self.functions += 1;
            visit::visit_impl_item_fn(self, item);
            self.functions -= 1;
        }
    }

    fn visit_stmt(&mut self, statement: &'ast Stmt) {
        if self.functions > 0 && !matches!(statement, Stmt::Item(_)) {
            let (start, end) = (statement.span().start(), statement.span().end());
            println!(
                "{}\t{}\t{}\t{}\t{}",
                self.file,
                start.line,
                start.column + 1,
                end.line,
                end.column + 1
            );
        }
        visit::visit_stmt(self, statement);
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    for file in std::env::args().skip(1) {
        let tree = syn::parse_file(&std::fs::read_to_string(&file)?)?;
        Lister {
            file: &file,
            functions: 0,
        }
        .visit_file(&tree);
    }
    Ok(())
}
