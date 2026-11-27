import unittest
from go1_navigation.tf_queue import PendingTF


class QueueTests(unittest.TestCase):
    def test_new_packets_keep_oldest_packet_until_it_can_be_transformed(self):
        q=PendingTF(.4)
        for i in range(6):q.add(10.+i*.05,i,10.+i*.05)
        self.assertEqual(q.retry_batch(10.25)[0],0)
        self.assertEqual(q.latest,5)

    def test_expired_and_future_packets_are_not_relabelled_fresh(self):
        q=PendingTF(.4);q.add(10.,'a',10.)
        self.assertEqual(q.retry_batch(10.5),[])
        q.add(11.,'future',10.5);self.assertEqual(q.items,[])

    def test_accepted_stamp_clears_older_samples_but_keeps_newer_pending(self):
        q=PendingTF(.4)
        for i in range(4):q.add(10.+i*.05,i,10.15)
        q.accepted(10.10);self.assertEqual(q.retry_batch(10.15),[3])

    def test_duplicate_stamps_do_not_expand_queue(self):
        q=PendingTF(.4)
        for i in range(30):q.add(10.,i,10.)
        self.assertEqual(len(q.items),1)

    def test_overflow_is_bounded_and_preserves_soon_transformable_oldest(self):
        q=PendingTF(.4,4)
        for i in range(10):q.add(10.+i*.01,i,10.1)
        self.assertEqual(len(q.items),4);self.assertEqual(q.items[0][1],0)
        self.assertEqual(q.latest,9);self.assertEqual(q.overflow,6)

    def test_retry_work_is_bounded(self):
        q=PendingTF(.5)
        for i in range(16):q.add(10.+i*.01,i,10.2)
        self.assertEqual(len(q.retry_batch(10.2)),6)

    def test_depth_ttl_is_separate_from_scan_ttl(self):
        scan=PendingTF(.4);depth=PendingTF(.5)
        for q in (scan,depth):q.add(10.,'packet',10.)
        self.assertEqual(scan.retry_batch(10.45),[])
        self.assertEqual(depth.retry_batch(10.45),['packet'])
