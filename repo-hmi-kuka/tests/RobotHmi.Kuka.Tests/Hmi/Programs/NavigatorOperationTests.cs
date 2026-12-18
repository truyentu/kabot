using System.IO;
using RobotController.UI.Hmi.Programs;
namespace RobotController.Tests.Hmi.Programs;
public class NavigatorOperationTests
{
 private static string Root()=>Path.Combine(Path.GetTempPath(),"RobotController-HmiTests",Guid.NewGuid().ToString("N"));
 [Fact] public void DuplicateRenameAndDeletePreserveIdentityAndImmutableHistory()
 {
  var root=Root();var store=new ProgramPairStore(root);var first=store.Create("Demo","DEF Demo()\n; raw\nEND","DEFDAT Demo\nENDDAT");
  var copy=store.Duplicate(first,"Copy");Assert.NotEqual(first.ModuleId,copy.ModuleId);Assert.Contains("DEF Copy()",copy.Source);
  var renamed=store.Rename(copy,"Renamed");Assert.Equal(copy.ModuleId,renamed.ModuleId);Assert.Equal(2,renamed.Revision);
  store.Delete(renamed);Assert.Single(store.List());Assert.True(Directory.Exists(Path.Combine(root,copy.ModuleId)));Assert.Throws<InvalidOperationException>(()=>store.Read(copy.ModuleId));
 }
 [Fact] public void UnsupportedRenameDoesNotRewriteRawStatements()
 {
  var store=new ProgramPairStore(Root());var first=store.Create("Demo","DEF Demo()\nDemo()\nEND","DEFDAT Demo\nENDDAT");
  Assert.Throws<InvalidOperationException>(()=>store.Rename(first,"Other"));Assert.Equal(first,store.Read(first.ModuleId));
 }
 [Fact] public void FailedTargetEntryNeverDiscardsDraft()
 {
  var store=new ProgramPairStore(Root());var old=new ProgramDocumentSession(store.Create("Demo","DEF Demo()\nEND","DEFDAT Demo\nENDDAT"));old.EditSource("raw draft");
  Assert.Throws<IOException>(()=>ProgramDocumentEntry.Resolve(old,DirtyDocumentChoice.Discard,store,()=>throw new IOException("target unavailable")));
  Assert.Equal("raw draft",old.Source);Assert.True(old.Dirty);
  Assert.Same(old,ProgramDocumentEntry.Resolve(old,DirtyDocumentChoice.Cancel,store,()=>throw new Exception("must not read")));
 }
 [Fact] public void ArchiveIsIndependentImmutableRamSnapshot()
 {
  var store=new ProgramPairStore(Root());var first=store.Create("Demo","SRC","DAT");var archive=new ProgramRamArchive();var snapshot=archive.Capture(first);
  store.Save(first,"changed","changed");Assert.Equal("SRC",snapshot.Pair.Source);Assert.Single(archive.Snapshots);Assert.Empty(new ProgramRamArchive().Snapshots);
 }

 [Fact] public void GuardedDeleteNeverTombstonesOpenSelectedOrProtectedModule()
 {
  var store=new ProgramPairStore(Root());var pair=store.Create("Demo","SRC","DAT");
  Assert.Throws<InvalidOperationException>(()=>store.Delete(pair,isOpen:true));
  Assert.Throws<InvalidOperationException>(()=>store.Delete(pair,isSelected:true));
  Assert.Throws<InvalidOperationException>(()=>store.Delete(pair,isProtected:true));Assert.Equal(pair,store.Read(pair.ModuleId));
 }
 [Theory] [InlineData(PairSaveStage.SourceWritten)] [InlineData(PairSaveStage.DataWritten)] [InlineData(PairSaveStage.BeforeCommit)]
 public void InterruptedRenamePreservesWholeOldPair(PairSaveStage stage)
 {
  var root=Root();var store=new ProgramPairStore(root);var pair=store.Create("Demo","DEF Demo()\nEND","DEFDAT Demo\nENDDAT");
  var fault=new ProgramPairStore(root,s=>{if(s==stage) throw new IOException("interrupted");});
  Assert.Throws<IOException>(()=>fault.Rename(pair,"Other"));Assert.Equal(pair,store.Read(pair.ModuleId));
 }
 [Fact] public void FailedSaveBeforeEntryPreservesOldDraftAndTarget()
 {
  var root=Root();var store=new ProgramPairStore(root);var first=store.Create("Demo","SRC","DAT");var target=store.Create("Target","target SRC","target DAT");
  var old=new ProgramDocumentSession(first);old.EditData("raw dat draft");
  var fault=new ProgramPairStore(root,s=>{if(s==PairSaveStage.BeforeCommit) throw new IOException("save unavailable");});
  Assert.Throws<IOException>(()=>ProgramDocumentEntry.Resolve(old,DirtyDocumentChoice.Save,fault,()=>target));
  Assert.Equal("raw dat draft",old.Data);Assert.Equal(first,old.Saved);Assert.Equal(target,store.Read(target.ModuleId));
 }
}
