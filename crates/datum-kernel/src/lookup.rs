//! A hash map to look things up in. It gives nothing out in its own order, which changes from run to run.

#![expect(clippy::disallowed_types)]

use std::collections::HashMap;
use std::hash::Hash;

pub(crate) struct Lookup<K, V>(HashMap<K, V>);

impl<K, V> Default for Lookup<K, V> {
    fn default() -> Self {
        Lookup(HashMap::new())
    }
}

impl<K: Eq + Hash, V: Default> Lookup<K, V> {
    pub(crate) fn get(&self, key: &K) -> Option<&V> {
        self.0.get(key)
    }

    pub(crate) fn at(&mut self, key: K) -> &mut V {
        self.0.entry(key).or_default()
    }

    /// Whether `key` is new.
    pub(crate) fn add(&mut self, key: K) -> bool {
        self.0.insert(key, V::default()).is_none()
    }
}
